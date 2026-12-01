"""Risk channels and lap statistics. Observation only.

This node never writes memory. Keeping risk computation in one place means all
all methods are scored by identical maths, so no reviewer can argue the
Risk-Only baseline was handicapped to make the History-Aware candidate look good.

Channels are instantaneous. Anything requiring a duration test -- "throttle has
been saturated for a sustained time" -- belongs to state_machine, which owns the
temporal logic.
"""

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistWithCovarianceStamped
from sensor_msgs.msg import Imu

from autonoma_msgs.msg import PowertrainData, VehicleData
from l2l_msgs.msg import Attribution, LapSummary, RiskReport, TrackPosition


def saturating(value, lower, upper):
    """Map ``value`` to 0 below ``lower`` and 1 at ``upper``, linearly between."""
    if upper <= lower:
        return 0.0
    return max(0.0, min(1.5, (value - lower) / (upper - lower)))


class MeasurementNode(Node):
    def __init__(self):
        super().__init__("racing_measurement")

        self.declare_parameter("lateral_max_m", 2.0)
        self.declare_parameter("risk_exponent_p", 2.0)
        self.declare_parameter("beta_deadzone_deg", 3.0)
        self.declare_parameter("beta_max_deg", 12.0)
        self.declare_parameter("steering_max_deg", 180.0)
        self.declare_parameter("speed_error_max_mps", 5.0)
        self.declare_parameter("throttle_saturation_frac", 0.95)
        self.declare_parameter("offtrack_lateral_m", 4.0)
        self.declare_parameter("publish_rate_hz", 100.0)

        self.lateral_max = float(self.get_parameter("lateral_max_m").value)
        self.exponent = float(self.get_parameter("risk_exponent_p").value)
        self.beta_deadzone = math.radians(float(self.get_parameter("beta_deadzone_deg").value))
        self.beta_max = math.radians(float(self.get_parameter("beta_max_deg").value))
        self.steering_max = float(self.get_parameter("steering_max_deg").value)
        self.speed_error_max = float(self.get_parameter("speed_error_max_mps").value)
        self.throttle_sat = float(self.get_parameter("throttle_saturation_frac").value)
        self.offtrack_lateral = float(self.get_parameter("offtrack_lateral_m").value)

        self.position = None
        self.beta = 0.0
        self.yaw_rate = 0.0
        self.steering_deg = 0.0
        self.throttle_frac = 0.0
        self.brake_frac = 0.0

        self.lap = None
        self.lap_start = None
        self.reset_lap_accumulators()

        self.create_subscription(TrackPosition, "/l2l/track_position", self.on_position, 10)
        self.create_subscription(
            TwistWithCovarianceStamped, "/COM/ins_twist", self.on_twist, 10
        )
        self.create_subscription(Imu, "/novatel_bottom/imu/data", self.on_imu, 10)
        self.create_subscription(VehicleData, "/vehicle_data", self.on_vehicle_data, 10)
        self.create_subscription(PowertrainData, "/powertrain_data", self.on_powertrain, 10)
        # Read only, for lap statistics. Attribution does not feed back into risk.
        self.create_subscription(Attribution, "/l2l/attribution", self.on_attribution, 10)

        self.pub_risk = self.create_publisher(RiskReport, "/l2l/risk", 10)
        self.pub_summary = self.create_publisher(LapSummary, "/l2l/lap_summary", 10)

        rate = float(self.get_parameter("publish_rate_hz").value)
        self.create_timer(1.0 / rate, self.update)
        self.get_logger().info("measurement running; r_boundary disabled (no track edges)")

    # ------------------------------------------------------------------

    def reset_lap_accumulators(self):
        self.abs_lateral = []
        self.speed_sq_error = []
        self.offtrack = 0
        self.max_abs_beta = 0.0
        self.saturated_samples = 0
        self.total_samples = 0
        self.states_seen = {}

    def on_twist(self, msg):
        vx = float(msg.twist.twist.linear.x)
        vy = float(msg.twist.twist.linear.y)
        # /COM/ins_twist is body frame (forward, left, up), so no yaw rotation.
        self.beta = 0.0 if math.hypot(vx, vy) < 1.0 else math.atan2(vy, vx)

    def on_imu(self, msg):
        self.yaw_rate = float(msg.angular_velocity.z)

    def on_vehicle_data(self, msg):
        self.steering_deg = abs(float(msg.steering_wheel_angle))
        self.brake_frac = max(0.0, min(1.0, float(msg.front_brake_pressure) / 6000.0))

    def on_powertrain(self, msg):
        self.throttle_frac = max(0.0, min(1.0, float(msg.throttle_position) / 100.0))

    def on_attribution(self, msg):
        key = (int(msg.segment), int(msg.state))
        self.states_seen[key] = self.states_seen.get(key, 0) + 1

    def on_position(self, msg):
        if self.lap is None:
            self.lap = int(msg.lap)
            self.lap_start = self.get_clock().now()
        elif int(msg.lap) != self.lap:
            self.emit_summary(int(msg.lap))
        self.position = msg

    # ------------------------------------------------------------------

    def update(self):
        p = self.position
        if p is None:
            return

        speed_error = float(p.v_cmd_now) - float(p.speed)

        r_tracking = min(
            1.5, (abs(p.lateral_m) / self.lateral_max) ** self.exponent
        )
        # Track boundaries are not available from the simulator yet, so this
        # channel is inert rather than silently wrong. The plan wants it kept in
        # the final paper, so it stays wired.
        r_boundary = 0.0
        r_stability = saturating(abs(self.beta), self.beta_deadzone, self.beta_max)
        r_actuator = min(1.5, self.steering_deg / self.steering_max)

        # Instantaneous only. A momentary shortfall is not infeasibility; the
        # duration test that turns this into SATURATED lives in state_machine.
        if self.throttle_frac >= self.throttle_sat and speed_error > 0.0:
            r_feasibility = min(1.5, speed_error / self.speed_error_max)
        else:
            r_feasibility = 0.0

        channels = (r_tracking, r_boundary, r_stability, r_actuator, r_feasibility)

        msg = RiskReport()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.s = float(p.s)
        msg.segment = int(p.segment)
        msg.r_tracking = float(r_tracking)
        msg.r_boundary = float(r_boundary)
        msg.r_stability = float(r_stability)
        msg.r_actuator = float(r_actuator)
        msg.r_feasibility = float(r_feasibility)
        # max, not mean: averaging dilutes one severe violation across several
        # safe channels, which is exactly the case that must not be ignored.
        msg.r_max = float(max(channels))
        msg.beta = float(self.beta)
        msg.yaw_rate = float(self.yaw_rate)
        msg.speed_error = float(speed_error)
        msg.throttle_frac = float(self.throttle_frac)
        msg.brake_frac = float(self.brake_frac)
        msg.steering_angle_deg = float(self.steering_deg)
        self.pub_risk.publish(msg)

        self.abs_lateral.append(abs(float(p.lateral_m)))
        self.speed_sq_error.append(speed_error * speed_error)
        self.max_abs_beta = max(self.max_abs_beta, abs(self.beta))
        self.total_samples += 1
        if abs(p.lateral_m) > self.offtrack_lateral:
            self.offtrack += 1
        if self.throttle_frac >= self.throttle_sat and speed_error > 0.0:
            self.saturated_samples += 1

    # ------------------------------------------------------------------

    def emit_summary(self, new_lap):
        now = self.get_clock().now()
        samples = max(1, self.total_samples)
        ordered = sorted(self.abs_lateral) or [0.0]

        msg = LapSummary()
        msg.header.stamp = now.to_msg()
        msg.lap = int(self.lap)
        # Lap 0 is the standing start: measured and logged, but excluded from
        # convergence statistics.
        msg.valid = bool(self.lap >= 1)
        msg.lap_time_s = float(
            (now - self.lap_start).nanoseconds * 1e-9 if self.lap_start else 0.0
        )
        msg.p95_abs_lateral_m = float(ordered[min(len(ordered) - 1, int(0.95 * len(ordered)))])
        msg.max_abs_lateral_m = float(ordered[-1])
        msg.min_edge_margin_m = float("nan")
        msg.offtrack_events = int(self.offtrack)

        counts = {}
        for (_, state), n in self.states_seen.items():
            counts[state] = counts.get(state, 0) + n
        msg.unsafe_segments = int(counts.get(Attribution.UNSAFE, 0))
        msg.transient_segments = int(counts.get(Attribution.TRANSIENT, 0))
        msg.saturated_segments = int(counts.get(Attribution.SATURATED, 0))

        msg.speed_rmse = float(math.sqrt(sum(self.speed_sq_error) / samples))
        msg.frac_saturated = float(self.saturated_samples / samples)
        msg.max_abs_beta = float(self.max_abs_beta)
        self.pub_summary.publish(msg)

        self.get_logger().info(
            f"lap {self.lap} done: t={msg.lap_time_s:.2f}s "
            f"p95|e_y|={msg.p95_abs_lateral_m:.2f}m rmse_v={msg.speed_rmse:.2f} "
            f"sat={msg.frac_saturated:.0%} offtrack={msg.offtrack_events}"
        )

        self.lap = new_lap
        self.lap_start = now
        self.reset_lap_accumulators()


def main(args=None):
    rclpy.init(args=args)
    node = MeasurementNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
