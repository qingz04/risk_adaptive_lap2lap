"""Experience attribution: why a segment executed the way it did.

The research layer. The same slow or messy execution demands opposite memory
actions depending on its cause, so this node answers one question per sample:
should this evidence be ignored, frozen, capped, punished, or rewarded?

Two distinctions carry the paper:

SATURATED vs UNSAFE
    SATURATED means the reference is not reachable longitudinally -- the car
    asks for 60 m/s and can only do 42. UNSAFE means the reference is
    dynamically too aggressive -- the speed is reached but sideslip, lateral
    error or edge risk is climbing. The first stops exploration; the second
    drives memory down hard.

TRANSIENT without an oracle
    A segment is TRANSIENT when ``v_env < v_mem``, i.e. the binding constraint
    came from the environment rather than from memory. The system knows this
    from its own signals; nothing has to label it. Attribution that depends on
    ground-truth labels is the main reviewer-facing weakness of the method.
"""

import math

import rclpy
from rclpy.node import Node

from autonoma_msgs.msg import VehicleData
from l2l_msgs.msg import Attribution, EnvConstraint, RiskReport, TrackPosition

SYS_STATE_DRIVING = 9


class AttributionNode(Node):
    def __init__(self):
        super().__init__("state_machine")

        self.declare_parameter("unsafe_risk_threshold", 1.0)
        self.declare_parameter("unsafe_clear_threshold", 0.8)
        self.declare_parameter("speed_error_threshold_mps", 3.0)
        self.declare_parameter("saturation_hold_s", 1.0)
        self.declare_parameter("throttle_saturation_frac", 0.95)
        self.declare_parameter("stability_ok_threshold", 0.8)
        self.declare_parameter("recovery_hold_s", 0.5)
        self.declare_parameter("recovery_max_m", 500.0)
        self.declare_parameter("recovery_speed_tolerance_mps", 1.0)

        # Loss of control. The risk channels describe a car that is still racing;
        # a spun car is a different regime and needs its own test.
        self.declare_parameter("spin_beta_deg", 60.0)
        self.declare_parameter("spin_yaw_rate", 1.5)
        self.declare_parameter("recover_beta_deg", 15.0)
        self.declare_parameter("recover_speed_frac", 0.6)
        self.declare_parameter("loss_clear_hold_s", 2.0)
        self.declare_parameter("incapacitated_speed_frac", 0.4)
        self.declare_parameter("incapacitated_hold_s", 2.0)

        self.unsafe_on = float(self.get_parameter("unsafe_risk_threshold").value)
        self.unsafe_off = float(self.get_parameter("unsafe_clear_threshold").value)
        self.speed_error_th = float(self.get_parameter("speed_error_threshold_mps").value)
        self.saturation_hold = float(self.get_parameter("saturation_hold_s").value)
        self.throttle_sat = float(self.get_parameter("throttle_saturation_frac").value)
        self.stability_ok = float(self.get_parameter("stability_ok_threshold").value)
        self.recovery_hold = float(self.get_parameter("recovery_hold_s").value)
        self.recovery_max_m = float(self.get_parameter("recovery_max_m").value)
        self.recovery_tol = float(self.get_parameter("recovery_speed_tolerance_mps").value)
        self.spin_beta = math.radians(float(self.get_parameter("spin_beta_deg").value))
        self.spin_yaw_rate = float(self.get_parameter("spin_yaw_rate").value)
        self.recover_beta = math.radians(float(self.get_parameter("recover_beta_deg").value))
        self.recover_frac = float(self.get_parameter("recover_speed_frac").value)
        self.loss_clear_hold = float(self.get_parameter("loss_clear_hold_s").value)
        self.incap_frac = float(self.get_parameter("incapacitated_speed_frac").value)
        self.incap_hold = float(self.get_parameter("incapacitated_hold_s").value)

        self.lost = False
        self.loss_clear_since = None
        self.incap_since = None

        self.position = None
        self.env = None
        self.sys_state = None
        self.was_unsafe = False

        self.saturation_since = None
        self.recovering = False
        self.recovery_hold_since = None
        self.recovery_start_s = None

        self.last_state = None

        self.create_subscription(TrackPosition, "/l2l/track_position", self.on_position, 10)
        self.create_subscription(EnvConstraint, "/l2l/env_constraint", self.on_env, 10)
        self.create_subscription(VehicleData, "/vehicle_data", self.on_vehicle_data, 10)
        self.create_subscription(RiskReport, "/l2l/risk", self.on_risk, 10)

        self.pub = self.create_publisher(Attribution, "/l2l/attribution", 10)
        self.get_logger().info("attribution running")

    def on_position(self, msg):
        self.position = msg

    def on_env(self, msg):
        self.env = msg

    def on_vehicle_data(self, msg):
        self.sys_state = int(msg.sys_state)

    # ------------------------------------------------------------------

    def on_risk(self, risk):
        """Risk drives the loop: one attribution per risk sample, same rate."""
        p = self.position
        if p is None:
            return

        now = self.get_clock().now()
        state, reason, lost = self.classify(p, risk, now)

        msg = Attribution()
        msg.header.stamp = now.to_msg()
        msg.state = state
        msg.segment = int(risk.segment)
        msg.s = float(risk.s)
        msg.reason = reason
        msg.loss_of_control = bool(lost)
        self.pub.publish(msg)

        if state != self.last_state:
            self.last_state = state
            self.get_logger().info(
                f"s={risk.s:7.1f} seg={risk.segment:3d} -> "
                f"{self.name_of(state)}: {reason}"
            )

    def classify(self, p, risk, now):
        # Priority: WARMUP > TRANSIENT > UNSAFE > SATURATED > VALID.
        # A stability spike caused by braking for an external constraint is not
        # evidence that the segment is slow, so it must not reduce v_mem -- but
        # it is still counted in the safety metrics by racing_measurement.

        if not p.lap_valid or p.lap == 0:
            self.reset_timers()
            return Attribution.WARMUP, "lap 0 / startup transient", False
        if self.sys_state is not None and self.sys_state != SYS_STATE_DRIVING:
            self.reset_timers()
            return Attribution.WARMUP, f"sys_state={self.sys_state}, not DRIVING", False

        transient, reason = self.check_transient(p, now)
        if transient:
            return Attribution.TRANSIENT, reason, False

        # Checked below TRANSIENT on purpose: if an external constraint forced
        # the emergency braking that caused the spin, the spin is attributable
        # to the disturbance, not to v_mem. Penalising memory there is exactly
        # the contamination this method exists to prevent. The safety event is
        # still counted by racing_measurement either way.
        loss, reason = self.check_loss_of_control(p, risk, now)
        if loss:
            # UNSAFE, not a separate state: a crash is real evidence that the
            # commanded speed was too high for this part of the track. The flag
            # rides alongside so speed_optimizer can settle the lap early.
            return Attribution.UNSAFE, reason, True

        if self.check_unsafe(risk):
            return Attribution.UNSAFE, f"r_max={risk.r_max:.2f}", False

        saturated, reason = self.check_saturated(risk, now)
        if saturated:
            return Attribution.SATURATED, reason, False

        return Attribution.VALID, f"clean, r_max={risk.r_max:.2f}", False

    def check_transient(self, p, now):
        """Binding now, or still recovering from a constraint that just cleared.

        The recovery window matters as much as the binding window. When a ghost
        disappears or a flag clears, the car is far below v_mem and accelerating
        at full throttle -- which is precisely the SATURATED signature. Without
        this, every segment downstream of every disturbance gets mislabelled.
        """
        binding = self.env is not None and bool(self.env.binding)
        if binding:
            self.recovering = True
            self.recovery_hold_since = None
            self.recovery_start_s = float(p.s)
            return True, f"v_env={self.env.v_env:.1f} < v_mem={p.v_mem_now:.1f}"

        if not self.recovering:
            return False, ""

        travelled = (float(p.s) - self.recovery_start_s) % float(p.track_length)
        if travelled > self.recovery_max_m:
            self.recovering = False
            return False, ""

        if float(p.speed) >= float(p.v_mem_now) - self.recovery_tol:
            if self.recovery_hold_since is None:
                self.recovery_hold_since = now
            held = (now - self.recovery_hold_since).nanoseconds * 1e-9
            if held >= self.recovery_hold:
                self.recovering = False
                return False, ""
        else:
            self.recovery_hold_since = None

        return True, f"recovering, {travelled:.0f} m since constraint cleared"

    def check_loss_of_control(self, p, risk, now):
        """The car has stopped racing the track: spun, sliding, or incapacitated.

        None of the five risk channels describes a car travelling backwards at
        full opposite lock, so that case needs its own test.

        This condition latches. During a spin the sideslip angle sweeps through
        the whole circle -- a recorded spin ran 39 deg, 175 deg, 4 deg, -32 deg
        over four consecutive samples -- so an instantaneous threshold drops out
        every time the car rotates past straight. Once lost, stay lost until the
        car is demonstrably driving again.
        """
        spinning = abs(risk.beta) > self.spin_beta or (
            abs(risk.yaw_rate) > self.spin_yaw_rate and p.speed > 1.0
        )

        # Speed collapsed to a fraction of what was commanded, throttle pinned.
        # Distinct from SATURATED: a saturated car is still travelling fast and
        # merely cannot reach the target, e.g. 42 m/s when asked for 60. A car
        # doing 5 m/s when asked for 53 is not saturated, it is wrecked.
        incapacitated = False
        if (
            p.v_cmd_now > 1.0
            and p.speed < self.incap_frac * p.v_cmd_now
            and risk.throttle_frac >= self.throttle_sat
        ):
            if self.incap_since is None:
                self.incap_since = now
            incapacitated = (
                now - self.incap_since
            ).nanoseconds * 1e-9 >= self.incap_hold
        else:
            self.incap_since = None

        if spinning or incapacitated:
            if not self.lost:
                self.lost = True
                self.get_logger().error(
                    f"LOSS OF CONTROL at s={p.s:.0f} seg={p.segment}: "
                    f"|beta|={math.degrees(abs(risk.beta)):.0f} deg "
                    f"yaw_rate={risk.yaw_rate:+.2f} rad/s "
                    f"speed={p.speed:.1f} commanded={p.v_cmd_now:.1f}"
                )
            self.loss_clear_since = None
            why = "spin" if spinning else "incapacitated"
            return True, (
                f"{why}: |beta|={math.degrees(abs(risk.beta)):.0f} deg "
                f"yaw={risk.yaw_rate:+.1f} rad/s v={p.speed:.1f}/{p.v_cmd_now:.0f}"
            )

        if not self.lost:
            return False, ""

        # Latched. Clear only once the car is pointing where it is going and has
        # recovered a sensible fraction of the commanded speed, held for a while.
        recovered = (
            abs(risk.beta) < self.recover_beta
            and p.speed > self.recover_frac * max(p.v_cmd_now, 1.0)
        )
        if recovered:
            if self.loss_clear_since is None:
                self.loss_clear_since = now
            held = (now - self.loss_clear_since).nanoseconds * 1e-9
            if held >= self.loss_clear_hold:
                self.lost = False
                self.loss_clear_since = None
                self.get_logger().info(
                    f"control recovered at s={p.s:.0f}, resuming normal attribution"
                )
                return False, ""
        else:
            self.loss_clear_since = None

        return True, f"recovering from loss of control, v={p.speed:.1f}/{p.v_cmd_now:.0f}"

    def check_unsafe(self, risk):
        """Hysteresis on entry and exit.

        With sensor noise a bare threshold chatters and fragments the segment
        labels, which then fragments the memory update.
        """
        if self.was_unsafe:
            self.was_unsafe = risk.r_max > self.unsafe_off
        else:
            self.was_unsafe = risk.r_max > self.unsafe_on
        return self.was_unsafe

    def check_saturated(self, risk, now):
        """Full throttle, persistent shortfall, but the car is still stable."""
        candidate = (
            risk.throttle_frac >= self.throttle_sat
            and risk.speed_error > self.speed_error_th
            and risk.r_stability < self.stability_ok
        )
        if not candidate:
            self.saturation_since = None
            return False, ""

        if self.saturation_since is None:
            self.saturation_since = now
        held = (now - self.saturation_since).nanoseconds * 1e-9
        if held < self.saturation_hold:
            return False, ""
        return True, f"e_v={risk.speed_error:.1f} m/s at full throttle for {held:.1f}s"

    def reset_timers(self):
        self.saturation_since = None
        self.recovering = False
        self.recovery_hold_since = None
        self.was_unsafe = False
        self.lost = False
        self.loss_clear_since = None
        self.incap_since = None

    @staticmethod
    def name_of(state):
        return {
            Attribution.WARMUP: "WARMUP",
            Attribution.TRANSIENT: "TRANSIENT",
            Attribution.SATURATED: "SATURATED",
            Attribution.UNSAFE: "UNSAFE",
            Attribution.VALID: "VALID",
        }.get(state, "?")


def main(args=None):
    rclpy.init(args=args)
    node = AttributionNode()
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
