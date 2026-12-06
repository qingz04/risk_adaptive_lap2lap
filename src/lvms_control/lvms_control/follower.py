import csv
import math
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from autonoma_msgs.msg import PowertrainData, VehicleData, VehicleInputs
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TwistWithCovarianceStamped
from rclpy.node import Node
from sensor_msgs.msg import Imu, NavSatFix
from std_msgs.msg import Float32


EARTH_RADIUS_M = 6378137.0

def clamp(value, minimum, maximum):
    return max(minimum, min(value, maximum))

class LvmsFollower(Node):
    def __init__(self):
        super().__init__("lvms_follower")
        self.declare_parameter("target_speed_mps", 15.0)

        # Pure Pursuit
        # Ld = clip(L0 + kv * v, Lmin, Lmax)
        self.declare_parameter("lookahead_base_m", 5.0)
        self.declare_parameter("lookahead_gain_s", 0.45)
        self.declare_parameter("lookahead_min_m", 8.0)
        self.declare_parameter("lookahead_max_m", 35.0)

        self.declare_parameter("wheelbase_m", 3.0)
        self.declare_parameter("steering_ratio", 15.015)
        self.declare_parameter("max_steering_cmd_deg", 200.0)

        # Steering command slew-rate limiter.
        # Keep this configurable because PAIRSim's actuator setting may differ.
        self.declare_parameter("max_steering_rate_deg_s", 360.0)


        # Speed Controller
        self.declare_parameter("speed_kp", 10.0)
        self.declare_parameter("speed_ki", 0.4)
        self.declare_parameter("speed_kd", 0.10)
        self.declare_parameter("speed_integral_limit", 100.0)

        # Existing PAIRSim command scaling retained as tunable parameters.
        self.declare_parameter("max_throttle_cmd", 100.0)
        self.declare_parameter("brake_gain", 1500.0)
        self.declare_parameter("max_brake_cmd", 9000.0)
        # Persistent-change study hook: models an actuator effectiveness loss
        # after the controller, so controller gains remain fixed.
        self.declare_parameter("brake_actuator_effectiveness", 1.0)

        self.declare_parameter("launch_gear", 4)
        self.declare_parameter("launch_exit_speed_mps", 15.0)
        self.declare_parameter("launch_max_throttle", 40.0)
        self.declare_parameter("launch_throttle_ramp_pct_s", 10.0)

        self.declare_parameter("shift_pulse_s", 0.12)
        self.declare_parameter("shift_reset_s", 0.18)
        # Gearbox
        self.declare_parameter("upshift_rpm", 6800.0)
        self.declare_parameter("downshift_rpm", 4000.0)
        self.declare_parameter("max_gear", 6)
        self.declare_parameter("max_path_distance_m", 30.0)
        # Search only near previous nearest point after initialization.
        self.declare_parameter("nearest_search_window", 100)

        # I/O Declarations
        self.declare_parameter("path_file", "") # Declare the path file here
        self.declare_parameter("gps_topic", "/novatel_bottom/fix")
        self.declare_parameter("imu_topic", "/novatel_bottom/imu/data")
        self.declare_parameter("odom_topic", "/COM/ins_twist")
        self.declare_parameter("command_topic", "/vehicle_inputs")

        # Spatial speed reference from racing_reference. When it is absent or
        # stale the follower falls back to target_speed_mps, so it still runs
        # standalone for controller debugging.
        self.declare_parameter("v_cmd_topic", "/l2l/v_cmd")
        self.declare_parameter("v_cmd_timeout_s", 0.5)

        # Feedforward on the commanded acceleration. racing_reference now ramps
        # v_cmd down ahead of a slow segment, so its rate of change states how
        # hard the car is meant to be braking. Feeding that forward removes the
        # lag a pure PID has on a ramp -- it no longer has to wait for the error
        # to build before it reacts.
        self.declare_parameter("accel_feedforward_gain", 0.5)
        # Optional launch-off experiment knob. Positive speed-reference slopes
        # were previously ignored, so the PID waited for a speed error before
        # adding power on corner exits and after the start/finish line.
        self.declare_parameter("positive_accel_feedforward_gain", 0.0)
        self.declare_parameter("positive_accel_feedforward_cap_pct", 20.0)
        self.declare_parameter("v_cmd_rate_tau_s", 0.1)

        # Loss-of-control recovery. Without it the controller keeps commanding
        # the racing reference into a spinning car -- full throttle, full
        # opposite lock -- which prolongs the spin, and then leaves the car
        # stopped in a high gear where it cannot pull away.
        self.declare_parameter("recovery_beta_deg", 60.0)
        self.declare_parameter("recovery_yaw_rate", 1.5)
        self.declare_parameter("recovery_exit_speed_mps", 5.0)
        self.declare_parameter("recovery_brake_cmd", 2000.0)
        self.declare_parameter("recovery_timeout_s", 20.0)
        # Sideslip only means a spin above this speed. A car creeping backwards
        # down the banking also reads beta near 180 degrees, and treating that
        # as a spin put the controller in a loop: recover, hand back to launch,
        # roll back, recover again.
        self.declare_parameter("spin_min_speed_mps", 5.0)
        # Below this, hold the wheels straight. Pure Pursuit asks for full lock
        # whenever the car is pointed away from the line, and at a standstill
        # that is just tyre scrub the engine has to overcome before the car can
        # move at all. Straighten first, steer once it is rolling.
        self.declare_parameter("straighten_speed_mps", 3.0)
        self.declare_parameter("origin_lat_deg", 36.274499)
        self.declare_parameter("origin_lon_deg", -115.012626)

        share = get_package_share_directory("lvms_control")
        path_file = str(self.get_parameter("path_file").value)
        if not path_file:
            path_file = share + "/data/lvms_track.csv"

        with open(path_file, newline="", encoding="utf-8") as csv_file:
            self.raw_path = [(float(row["x_east_m"]), float(row["y_north_m"]))
                             for row in csv.DictReader(csv_file)]


        # -------------------------
        # Vehicle state
        # -------------------------
        self.path = None
        self.position = None
        self.yaw = None
        self.yaw_rate = 0.0

        self.vx = None
        self.vy = None
        self.speed = None
        self.beta = 0.0

        self.engine_rpm = None
        self.current_gear = None
        self.sys_state = None

        # -------------------------
        # Controller memory
        # -------------------------
        self.last_control_time = time.monotonic()
        self.last_speed_error = 0.0
        self.speed_integral = 0.0
        self.last_steering_cmd = 0.0
        self.last_nearest = None

        self.v_cmd = None
        self.last_v_cmd_time = None
        self.v_cmd_source_logged = None
        self.v_cmd_rate = 0.0


        # Launch state
        self.launch_mode = True
        self.launch_start_time = time.monotonic()

        # Recovery state
        self.recovering = False
        self.recovery_start = None
        self.recovery_warned = False

        # Gear shift pulse state
        self.shift_phase = "READY"
        self.shift_phase_time = time.monotonic()
        self.shift_requested_gear = None

        # -------------------------
        # Health / logging
        # -------------------------
        self.last_fix_time = None
        self.last_imu_time = None
        self.last_odom_time = None
        self.last_powertrain_time = None
        self.last_vehicle_data_time = None

        self.last_reported_sys_state = None
        self.command_count = 0
        self.warned_off_path = False
        self.last_debug_log = 0.0
        self.last_stale_sources = None

        self.create_subscription(
            NavSatFix, self.get_parameter("gps_topic").value, self.on_fix, 10)
        self.create_subscription(
            Imu, self.get_parameter("imu_topic").value, self.on_imu, 10)
        self.create_subscription(
            TwistWithCovarianceStamped,
            self.get_parameter("odom_topic").value,
            self.on_odom,10)
        
        self.create_subscription(PowertrainData, "/powertrain_data", self.on_powertrain, 10)
        self.create_subscription(VehicleData, "/vehicle_data", self.on_vehicle_data, 10)
        self.create_subscription(
            Float32, self.get_parameter("v_cmd_topic").value, self.on_v_cmd, 10)
        self.command_pub = self.create_publisher(
            VehicleInputs, self.get_parameter("command_topic").value, 10)
        self.create_timer(0.02, self.control)  # 50 Hz
        self.get_logger().info(f"Loaded {len(self.raw_path)} LVMS path points")

    def on_fix(self, msg):
        if not math.isfinite(msg.latitude) or not math.isfinite(msg.longitude):
            return
        lat0 = math.radians(float(self.get_parameter("origin_lat_deg").value))
        lon0 = float(self.get_parameter("origin_lon_deg").value)
        x_east = math.radians(msg.longitude - lon0) * EARTH_RADIUS_M * math.cos(lat0)
        y_north = math.radians(msg.latitude - float(self.get_parameter("origin_lat_deg").value)) * EARTH_RADIUS_M
        self.position = (x_east, y_north)
        self.last_fix_time = time.monotonic()

    def on_imu(self, msg):
        q = msg.orientation
        norm = math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w)
        if norm < 1e-6:
            return

        x, y, z, w = q.x/norm, q.y/norm, q.z/norm, q.w/norm

        self.yaw = math.atan2(
            2.0 * (w*z + x*y),
            1.0 - 2.0 * (y*y + z*z)
    )

        self.yaw_rate = float(msg.angular_velocity.z)

        self.last_imu_time = time.monotonic()

    def on_odom(self, msg):
        self.vx = float(msg.twist.twist.linear.x)
        self.vy = float(msg.twist.twist.linear.y)

        self.speed = math.hypot(self.vx, self.vy)

        if self.speed > 1.0:
            self.beta = math.atan2(self.vy, self.vx)
        else:
            self.beta = 0.0

        self.last_odom_time = time.monotonic()

    def on_powertrain(self, msg):
        self.engine_rpm = float(msg.engine_rpm)
        self.current_gear = max(1, int(msg.current_gear))
        self.last_powertrain_time = time.monotonic()

    def on_vehicle_data(self, msg):
        self.sys_state = int(msg.sys_state)
        self.last_vehicle_data_time = time.monotonic()

    def on_v_cmd(self, msg):
        if not math.isfinite(msg.data):
            return
        value = float(msg.data)
        now = time.monotonic()

        if self.v_cmd is not None and self.last_v_cmd_time is not None:
            dt = now - self.last_v_cmd_time
            # Ignore absurd gaps: a stalled publisher would otherwise produce a
            # huge spurious rate on the first message after the gap.
            if 1e-3 < dt < 0.5:
                tau = float(self.get_parameter("v_cmd_rate_tau_s").value)
                alpha = dt / (tau + dt)
                self.v_cmd_rate += alpha * ((value - self.v_cmd) / dt - self.v_cmd_rate)

        self.v_cmd = value
        self.last_v_cmd_time = now

    def is_out_of_control(self):
        """Sliding rather than driving.

        Self-contained on purpose: the follower already measures body-frame
        velocity and yaw rate, so it needs no new dependency on the research
        packages to protect itself. state_machine makes the same call for the
        memory side, with its own thresholds.
        """
        if self.speed is None:
            return False

        yaw_limit = float(self.get_parameter("recovery_yaw_rate").value)
        if self.speed > 1.0 and abs(self.yaw_rate) > yaw_limit:
            return True

        # Sideslip needs real speed behind it to mean a spin. Rolling backwards
        # at walking pace reads beta ~ 180 too, and is a different problem.
        spin_min = float(self.get_parameter("spin_min_speed_mps").value)
        if self.speed < spin_min:
            return False
        beta_limit = math.radians(
            float(self.get_parameter("recovery_beta_deg").value)
        )
        return abs(self.beta) > beta_limit

    def update_recovery(self, now):
        """Enter recovery on a spin, leave it once the car is slow and settled.

        Leaving re-arms launch mode rather than returning straight to the racing
        reference. A car that has just stopped is in the same situation as one
        on the grid, and the standing-start sequence already knows how to walk
        the gearbox back up and feed throttle in gradually.
        """
        if not self.recovering:
            if self.is_out_of_control():
                self.recovering = True
                self.recovery_start = now
                self.recovery_warned = False
                self.speed_integral = 0.0
                self.get_logger().error(
                    f"loss of control: beta={math.degrees(self.beta):.0f} deg "
                    f"yaw_rate={self.yaw_rate:+.2f} rad/s speed={self.speed:.1f} "
                    "-- closing throttle, braking straight"
                )
            return

        held = now - self.recovery_start
        exit_speed = float(self.get_parameter("recovery_exit_speed_mps").value)

        settled = self.speed <= exit_speed and not self.is_out_of_control()
        # Also wait for 1st gear. Handing off any earlier is what left the car
        # stopped in 4th: launch mode would then hold that gear, because it only
        # ever shifts up towards its target.
        in_launchable_gear = (self.current_gear or 1) <= 1

        if settled and in_launchable_gear:
            self.recovering = False
            self.launch_mode = True
            self.launch_start_time = now
            self.shift_phase = "READY"
            self.shift_requested_gear = None
            self.speed_integral = 0.0
            self.get_logger().info(
                f"settled at {self.speed:.1f} m/s after {held:.1f}s "
                f"in gear {self.current_gear}; re-arming launch sequence"
            )
            return

        timeout = float(self.get_parameter("recovery_timeout_s").value)
        if held > timeout and not self.recovery_warned:
            self.recovery_warned = True
            self.get_logger().error(
                f"still not settled after {held:.0f}s at {self.speed:.1f} m/s "
                "-- the car is probably against a wall; reset it in the simulator"
            )

    def pulse_shift(self, target_gear, now):
        """Step one gear toward ``target_gear`` using the edge pattern.

        PAIRSim acts on a *change* in the commanded gear, not on its value, so
        holding ``gear - 1`` on the wire does nothing at all. Each shift has to
        be a pulse followed by a return to the actual gear, which creates the
        next edge: 4 -> command 3 -> back to 4 -> command 3.

        Works in both directions. The launch sequencer this replaces only ever
        upshifted, so a car that stopped in 4th could never get back down to a
        gear it could pull away in.
        """
        current = max(1, self.current_gear or 1)
        if current == target_gear:
            self.shift_phase = "READY"
            self.shift_requested_gear = None
            return current

        step = 1 if target_gear > current else -1
        pulse_time = float(self.get_parameter("shift_pulse_s").value)
        reset_time = float(self.get_parameter("shift_reset_s").value)

        if self.shift_phase == "READY":
            self.shift_requested_gear = current + step
            self.shift_phase = "PULSE"
            self.shift_phase_time = now
            return self.shift_requested_gear

        if self.shift_phase == "PULSE":
            if now - self.shift_phase_time >= pulse_time:
                self.shift_phase = "RESET"
                self.shift_phase_time = now
            return self.shift_requested_gear or current

        # RESET: command the actual gear so the next request is a fresh edge.
        if now - self.shift_phase_time >= reset_time:
            self.shift_phase = "READY"
            self.shift_phase_time = now
            self.shift_requested_gear = None
        return current

    def normal_gear(self):
        """Racing gearbox: one step per control cycle, driven by engine speed."""
        gear = max(1, self.current_gear or 1)
        if self.engine_rpm >= float(self.get_parameter("upshift_rpm").value):
            return min(int(self.get_parameter("max_gear").value), gear + 1)
        if self.engine_rpm <= float(self.get_parameter("downshift_rpm").value):
            # This used to also require speed > 2 m/s, which deadlocked a
            # stopped car: below that it could never downshift, so it stayed in
            # the gear it crashed in with no torque to pull away -- and could
            # never exceed 2 m/s to earn the downshift.
            return max(1, gear - 1)
        return gear

    def recovery_command(self, now):
        """Throttle shut, gentle straight-line brake, gearbox pulsed down to 1st.

        Gentle rather than hard: locking the wheels while the car is already
        sideways extends the slide instead of ending it.
        """
        brake = float(self.get_parameter("recovery_brake_cmd").value)
        return 0.0, brake, self.pulse_shift(1, now)

    def feedforward_effort(self):
        """Longitudinal effort implied by the reference slope.

        Braking feedforward retains the established gain. Acceleration
        feedforward is separately configurable and launch-off by default; it
        lets an experiment test whether acting on a rising reference reduces
        the measured speed gap without changing paper-baseline runs.
        """
        if self.v_cmd_rate >= 0.0:
            gain = float(self.get_parameter("positive_accel_feedforward_gain").value)
            cap = max(0.0, float(self.get_parameter("positive_accel_feedforward_cap_pct").value))
            return clamp(self.v_cmd_rate * gain, 0.0, cap)
        return self.v_cmd_rate * float(self.get_parameter("accel_feedforward_gain").value)

    def resolve_target_speed(self):
        """Prefer the spatial reference; fall back to the constant parameter.

        The fallback keeps the follower usable on its own, but a silent fallback
        during a learning run would look exactly like a learner that stopped
        updating, so the transition is logged on change.
        """
        fresh = not self.stale(
            self.last_v_cmd_time,
            float(self.get_parameter("v_cmd_timeout_s").value),
        )
        if fresh and self.v_cmd is not None:
            source, target = "l2l", self.v_cmd
        else:
            source = "param"
            target = float(self.get_parameter("target_speed_mps").value)

        if source != self.v_cmd_source_logged:
            self.v_cmd_source_logged = source
            if source == "l2l":
                self.get_logger().info("speed reference: /l2l/v_cmd")
            else:
                self.get_logger().warning(
                    f"speed reference: falling back to target_speed_mps="
                    f"{target:.1f} (no fresh /l2l/v_cmd)"
                )
        return target

    def stale(self, stamp, timeout=1.0):
        return stamp is None or time.monotonic() - stamp > timeout

    def publish_command(self, throttle, brake, steering, gear):
        msg = VehicleInputs()
        msg.throttle_cmd = float(throttle)
        brake_effectiveness = clamp(
            float(self.get_parameter("brake_actuator_effectiveness").value),
            0.0,
            1.0,
        )
        msg.brake_cmd = float(brake) * brake_effectiveness
        msg.steering_cmd = float(steering)
        msg.gear_cmd = int(gear)

        msg.throttle_cmd_count = self.command_count
        msg.brake_cmd_count = self.command_count
        msg.steering_cmd_count = self.command_count
        self.command_count = (self.command_count + 1) % 256
        self.command_pub.publish(msg)


    def adaptive_lookahead(self):
        v = 0.0 if self.speed is None else self.speed

        l0 = float(self.get_parameter("lookahead_base_m").value)
        kv = float(self.get_parameter("lookahead_gain_s").value)
        lmin = float(self.get_parameter("lookahead_min_m").value)
        lmax = float(self.get_parameter("lookahead_max_m").value)

        return clamp(l0 + kv * v, lmin, lmax)\


    def find_nearest(self, px, py):
        """
        Initialize globally. Afterwards search only around the previous
        nearest index to reduce compute and avoid jumping to a nearby
        but topologically different part of the track.
        """
        n = len(self.path)

        if self.last_nearest is None:
            nearest = min(
                range(n),
                key=lambda j: (
                    (self.path[j][0] - px) ** 2
                    + (self.path[j][1] - py) ** 2
                ),
            )
            self.last_nearest = nearest
            return nearest

        window = int(self.get_parameter("nearest_search_window").value)
        candidates = [
            (self.last_nearest + offset) % n
            for offset in range(-window, window + 1)
        ]

        nearest = min(
            candidates,
            key=lambda j: (
                (self.path[j][0] - px) ** 2
                + (self.path[j][1] - py) ** 2
            ),
        )

        self.last_nearest = nearest
        return nearest


    def apply_steering_rate_limit(self, raw_steering, dt):
        max_rate = float(
            self.get_parameter("max_steering_rate_deg_s").value
        )

        max_step = max_rate * dt
        steering = clamp(
            raw_steering,
            self.last_steering_cmd - max_step,
            self.last_steering_cmd + max_step,
        )

        self.last_steering_cmd = steering
        return steering

    def compute_longitudinal_control(self, target_speed, dt, a_ff=0.0):
        """
        Lightweight feedforward + feedback structure.

        For now a_ff defaults to 0 because this file still uses a constant
        target speed. Later, when v_ref(s) is available, compute a_ff from
        future reference speeds and pass it here.
        """
        kp = float(self.get_parameter("speed_kp").value)
        ki = float(self.get_parameter("speed_ki").value)
        kd = float(self.get_parameter("speed_kd").value)

        integral_limit = float(
            self.get_parameter("speed_integral_limit").value
        )
        max_throttle = float(
            self.get_parameter("max_throttle_cmd").value
        )
        brake_gain = float(self.get_parameter("brake_gain").value)
        max_brake = float(
            self.get_parameter("max_brake_cmd").value
        )

        speed_error = target_speed - self.speed
        derivative = (
            speed_error - self.last_speed_error
        ) / dt
        self.last_speed_error = speed_error

        # Conditional integration with anti-windup.
        #
        # The integral used to be computed into a local and never stored, so
        # self.speed_integral stayed at its initial 0.0 for the whole run. The
        # integral contribution collapsed to ki * error * dt -- about 0.008 at a
        # 1 m/s error -- leaving an effectively PD controller with a permanent
        # steady-state offset of roughly 1 m/s below target at cruise.
        #
        # Zeroing the integral whenever the error goes negative is also wrong
        # once v_cmd(s) varies spatially: the error then crosses zero constantly
        # and ki would never accumulate. Hold it instead, and only when the
        # actuator is already saturated in the direction the error would push it
        # further.
        candidate_integral = clamp(
            self.speed_integral + speed_error * dt,
            -integral_limit,
            integral_limit,
        )

        def effort_with(integral):
            return kp * speed_error + ki * integral + kd * derivative + a_ff

        effort = effort_with(candidate_integral)
        brake_saturation_effort = (
            -max_brake / brake_gain if brake_gain > 0.0 else -1.0e9
        )
        winding_up = (effort > max_throttle and speed_error > 0.0) or (
            effort < brake_saturation_effort and speed_error < 0.0
        )
        if winding_up:
            effort = effort_with(self.speed_integral)
        else:
            self.speed_integral = candidate_integral

        if effort >= 0.0:
            throttle = clamp(effort, 0.0, max_throttle)
            brake = 0.0
        else:
            throttle = 0.0
            brake = clamp(-brake_gain * effort, 0.0, max_brake)

        return throttle, brake, speed_error
    

    # ============================================================
    # Main control loop
    # ============================================================

    def control(self):
        stale_sources = [
            name
            for name, stamp in (
                ("fix", self.last_fix_time),
                ("imu", self.last_imu_time),
                ("odom", self.last_odom_time),
                ("powertrain", self.last_powertrain_time),
                ("vehicle_data", self.last_vehicle_data_time),
            )
            if self.stale(stamp)
        ]

        if stale_sources:
            stale_key = ", ".join(stale_sources)

            if stale_key != self.last_stale_sources:
                self.get_logger().warning(
                    f"Waiting for fresh telemetry: {stale_key}"
                )
                self.last_stale_sources = stale_key

            self.publish_command(
                0.0,
                1500.0,
                0.0,
                max(1, self.current_gear or 1),
            )
            return

        self.last_stale_sources = None

        if self.sys_state != 9:
            if self.sys_state != self.last_reported_sys_state:
                self.get_logger().warning(
                    f"Raptor sys_state={self.sys_state}; "
                    "enable Hot Start Raptor or complete its start sequence"
                )
                self.last_reported_sys_state = self.sys_state

            self.publish_command(
                0.0,
                1500.0,
                0.0,
                self.current_gear,
            )
            return

        self.last_reported_sys_state = self.sys_state

        # --------------------------------------------------------
        # Build closed path starting near spawn
        # --------------------------------------------------------
        if self.path is None:
            px, py = self.position

            entry = min(
                range(len(self.raw_path)),
                key=lambda j: (
                    (self.raw_path[j][0] - px) ** 2
                    + (self.raw_path[j][1] - py) ** 2
                ),
            )

            self.path = (
                self.raw_path[entry:]
                + self.raw_path[:entry]
            )

            self.last_nearest = 0

            ex, ey = self.raw_path[entry]
            self.get_logger().info(
                f"Starting LVMS path at sample {entry}; "
                f"spawn-to-path distance="
                f"{math.hypot(ex - px, ey - py):.1f} m"
            )

        px, py = self.position

        # --------------------------------------------------------
        # Local nearest-point search
        # --------------------------------------------------------
        nearest = self.find_nearest(px, py)

        path_distance = math.hypot(
            self.path[nearest][0] - px,
            self.path[nearest][1] - py,
        )

        if path_distance > float(
            self.get_parameter("max_path_distance_m").value
        ):
            if not self.warned_off_path:
                self.get_logger().error(
                    f"Car is {path_distance:.1f} m from LVMS path; "
                    f"nearest sample {nearest} is "
                    f"ENU=({self.path[nearest][0]:.1f}, "
                    f"{self.path[nearest][1]:.1f}) m. "
                    "Place/reset the car on the reference path"
                )
                self.warned_off_path = True

            self.publish_command(
                0.0,
                1500.0,
                0.0,
                max(1, self.current_gear),
            )
            return

        self.warned_off_path = False


        # --------------------------------------------------------
        # Adaptive Pure Pursuit
        # --------------------------------------------------------
        lookahead = self.adaptive_lookahead()

        target = nearest
        distance = 0.0

        while distance < lookahead:
            nxt = (target + 1) % len(self.path)

            ax, ay = self.path[target]
            bx, by = self.path[nxt]

            distance += math.hypot(
                bx - ax,
                by - ay,
            )
            target = nxt

        dx = self.path[target][0] - px
        dy = self.path[target][1] - py

        # ENU -> vehicle frame:
        # x forward, y left
        x_forward = (
            math.cos(self.yaw) * dx
            + math.sin(self.yaw) * dy
        )
        y_left = (
            -math.sin(self.yaw) * dx
            + math.cos(self.yaw) * dy
        )

        alpha = math.atan2(
            y_left,
            x_forward,
        )

        ld = max(
            math.hypot(dx, dy),
            1.0,
        )

        curvature = (
            2.0
            * math.sin(alpha)
            / ld
        )

        wheel_angle = math.atan(
            float(
                self.get_parameter("wheelbase_m").value
            )
            * curvature
        )

        raw_steering = (
            math.degrees(wheel_angle)
            * float(
                self.get_parameter("steering_ratio").value
            )
        )

        steering_limit = float(
            self.get_parameter(
                "max_steering_cmd_deg"
            ).value
        )

        raw_steering = clamp(
                        raw_steering,
            -steering_limit,
            steering_limit,
        )

        # --------------------------------------------------------
        # Timing
        # --------------------------------------------------------
        now = time.monotonic()
        dt = clamp(
            now - self.last_control_time,
            0.01,
            0.2,
        )
        self.last_control_time = now

        # --------------------------------------------------------
        # Loss-of-control recovery, checked before anything asks for speed.
        # --------------------------------------------------------
        self.update_recovery(now)

        # Straighten up while recovering or crawling. Pure Pursuit demands full
        # lock whenever the car points away from the line, and at a standstill
        # that only loads the front tyres with scrub the engine has to overcome
        # before the car moves at all. Get it rolling straight, then let Pure
        # Pursuit bring it back to the line.
        straighten_speed = float(
            self.get_parameter("straighten_speed_mps").value
        )
        if self.recovering or (self.speed or 0.0) < straighten_speed:
            raw_steering = 0.0

        steering = self.apply_steering_rate_limit(
            raw_steering,
            dt,
        )

        if self.recovering:
            throttle, brake, gear = self.recovery_command(now)
            self.publish_command(throttle, brake, steering, gear)
            if now - self.last_debug_log >= 1.0:
                self.get_logger().warning(
                    f"RECOVERING: speed={self.speed:.1f} m/s, "
                    f"beta={math.degrees(self.beta):.1f} deg, "
                    f"yaw_rate={self.yaw_rate:+.2f} rad/s, "
                    f"gear={self.current_gear}->{gear}, brake={brake:.0f}"
                )
                self.last_debug_log = now
            return

        # --------------------------------------------------------
        # Longitudinal control
        # --------------------------------------------------------
        target_speed = self.resolve_target_speed()

        # racing_reference ramps v_cmd down ahead of a slow segment, so the rate
        # of change of that scalar carries the preview. The controller still
        # never sees the profile or knows what a segment is.
        throttle, brake, speed_error = (
            self.compute_longitudinal_control(
                target_speed,
                dt,
                a_ff=self.feedforward_effort(),
            )
        )

        # --------------------------------------------------------
        # Launch / Gear command
        # --------------------------------------------------------

        if self.launch_mode:

            launch_target_gear = int(
                self.get_parameter("launch_gear").value
            )

            current_gear = max(1, self.current_gear or 1)

            # A standstill start needs first gear. Heading straight for the
            # configured launch gear works on the flat pit lane but not on the
            # banking, where 4th has nowhere near the torque to pull away and
            # the car simply rolls back down the slope.
            target_gear = launch_target_gear if (self.speed or 0.0) > 5.0 else 1
            gear = self.pulse_shift(target_gear, time.monotonic())

            launch_time = time.monotonic() - self.launch_start_time

            launch_max_throttle = float(
                self.get_parameter("launch_max_throttle").value
            )

            ramp_rate = float(
                self.get_parameter(
                    "launch_throttle_ramp_pct_s"
                ).value
            )

            throttle_limit = min(
                launch_max_throttle,
                5.0 + ramp_rate * launch_time
            )

            # While gearbox is still climbing toward 4th,
            # keep throttle very small.
            if current_gear != launch_target_gear:
                throttle = min(throttle, 25.0)
            else:
                throttle = min(throttle, throttle_limit)

            launch_exit_speed = float(
                self.get_parameter(
                    "launch_exit_speed_mps"
                ).value
            )

            # Only exit launch after:
            # 1. actually reaching launch gear
            # 2. reaching sufficient speed
            #
            # The threshold must stay below the speed actually being commanded.
            # With launch_exit_speed_mps equal to the target, the car can never
            # exceed it, so launch mode never exits: throttle stays capped and
            # the normal gearbox logic is never reached. Scaling against the
            # live target keeps the exit reachable whether v_cmd is 10 or 60.
            exit_speed = min(launch_exit_speed, 0.9 * target_speed)
            if (
                current_gear == launch_target_gear
                and self.speed >= exit_speed
            ):
                self.launch_mode = False
                self.speed_integral = 0.0

                self.get_logger().info(
                    f"Launch complete: "
                    f"gear={current_gear}, "
                    f"speed={self.speed:.1f} m/s "
                    "-> normal racing mode"
                )

        else:
            # --------------------------------------------------------
            # Normal racing gearbox
            # --------------------------------------------------------
            gear = self.normal_gear()

        # --------------------------------------------------------
        # Send command
        # --------------------------------------------------------
        self.publish_command(
            throttle,
            brake,
            steering,
            gear,
        )

        # --------------------------------------------------------
        # Debug log
        # --------------------------------------------------------
        if now - self.last_debug_log >= 1.0:
            self.get_logger().info(
                f"track: sample={nearest}, "
                f"distance={path_distance:.1f} m, "
                f"speed={self.speed:.1f} m/s, "
                f"vx={self.vx:.1f}, vy={self.vy:.1f}, "
                f"beta={math.degrees(self.beta):.2f} deg, "
                f"yaw_rate={self.yaw_rate:.2f} rad/s, "
                f"target={target_speed:.1f} m/s, "
                f"Ld={lookahead:.1f} m, "
                f"alpha={math.degrees(alpha):.1f} deg, "
                f"steer_raw={raw_steering:.1f} deg, "
                f"steer={steering:.1f} deg, "
                f"v_cmd_rate={self.v_cmd_rate:+.1f} m/s2, "
                f"throttle={throttle:.1f}%, "
                f"brake={brake:.0f}, "
                f"gear_actual={self.current_gear}, "
                f"gear_cmd={gear}, "
                f"shift_phase={self.shift_phase}, "
                f"launch={self.launch_mode}"
            )
            self.last_debug_log = now

def main(args=None):
    rclpy.init(args=args)
    node = LvmsFollower()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        if rclpy.ok():
            node.publish_command(
                0.0,
                3000.0,
                0.0,
                max(1, node.current_gear or 1),
            )
            node.destroy_node()
            rclpy.shutdown()
        else:
            node.destroy_node()


if __name__ == "__main__":
    main()
