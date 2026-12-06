"""Experience attribution: why a segment executed the way it did.

One label per risk sample, answering a single question: should this evidence be
ignored, frozen, capped, punished, or rewarded? The same slow or messy
execution demands opposite memory actions depending on its cause.

    WARMUP      standing start / reset / not DRIVING      -> ignore
    TRANSIENT   an external constraint was binding        -> freeze v_mem
    UNSAFE      dynamically too aggressive                -> never raise v_mem
    SATURATED   longitudinally unreachable                -> stop exploring up
    VALID       clean execution                           -> may explore up

Priority when several apply: WARMUP > TRANSIENT > UNSAFE > SATURATED > VALID.

Two distinctions carry the method:

SATURATED vs UNSAFE
    SATURATED means the reference is not reachable longitudinally -- the car
    asks for 60 m/s and can only do 42. UNSAFE means the reference is
    dynamically too aggressive. The first stops exploration; the second must
    not be allowed to raise memory.

TRANSIENT without an oracle
    A segment is TRANSIENT when the binding constraint came from the
    environment rather than from memory, which the system knows from its own
    signals. Attribution that depends on ground-truth labels would be the main
    reviewer-facing weakness of the method; this avoids it.

Two parameters select the experiment arm:

``risk_channels_for_learning``
    Which RiskReport channels the UNSAFE test may see. The published report is
    unchanged, and the independent safety monitor and runtime stability
    governor never consult this.
``saturated_gate_enabled``
    Whether the execution-feasibility label is assigned at all. It is
    independent of the channel list on purpose: RA-SF removes feasibility from
    the UNSAFE test but keeps SATURATED, while RA-TSA removes both.
"""

import math

import rclpy
from rclpy.node import Node

from autonoma_msgs.msg import VehicleData
from l2l_msgs.msg import Attribution, EnvConstraint, RiskReport, TrackPosition

SYS_STATE_DRIVING = 9
CHANNELS = ("tracking", "stability", "actuator", "feasibility")


class AttributionNode(Node):

    def __init__(self):
        super().__init__("state_machine")
        p = self.declare_parameter

        p("risk_channels_for_learning", ",".join(CHANNELS))
        p("saturated_gate_enabled", True)

        p("unsafe_risk_threshold", 1.0)
        p("unsafe_clear_threshold", 0.8)
        p("speed_error_threshold_mps", 3.0)
        p("saturation_hold_s", 1.0)
        p("throttle_saturation_frac", 0.95)
        p("stability_ok_threshold", 0.8)

        p("recovery_hold_s", 0.5)
        p("recovery_max_m", 500.0)
        p("recovery_speed_tolerance_mps", 1.0)

        # Loss of control. The risk channels describe a car that is still
        # racing; a spun car is a different regime and needs its own test.
        p("spin_beta_deg", 60.0)
        p("spin_yaw_rate", 1.5)
        p("recover_beta_deg", 15.0)
        p("recover_speed_frac", 0.6)
        p("loss_clear_hold_s", 2.0)
        p("incapacitated_speed_frac", 0.4)
        p("incapacitated_hold_s", 2.0)

        g = lambda name: self.get_parameter(name).value

        self.channels = tuple(
            item.strip().lower()
            for item in str(g("risk_channels_for_learning")).split(",")
            if item.strip()
        )
        unknown = set(self.channels) - set(CHANNELS)
        if not self.channels or unknown:
            raise ValueError(f"risk channels must be a non-empty subset of {CHANNELS}")
        self.saturated_gate = bool(g("saturated_gate_enabled"))

        self.unsafe_on = float(g("unsafe_risk_threshold"))
        self.unsafe_off = float(g("unsafe_clear_threshold"))
        self.speed_error_th = float(g("speed_error_threshold_mps"))
        self.saturation_hold = float(g("saturation_hold_s"))
        self.throttle_sat = float(g("throttle_saturation_frac"))
        self.stability_ok = float(g("stability_ok_threshold"))

        self.recovery_hold = float(g("recovery_hold_s"))
        self.recovery_max_m = float(g("recovery_max_m"))
        self.recovery_tol = float(g("recovery_speed_tolerance_mps"))

        self.spin_beta = math.radians(float(g("spin_beta_deg")))
        self.spin_yaw_rate = float(g("spin_yaw_rate"))
        self.recover_beta = math.radians(float(g("recover_beta_deg")))
        self.recover_frac = float(g("recover_speed_frac"))
        self.loss_clear_hold = float(g("loss_clear_hold_s"))
        self.incap_frac = float(g("incapacitated_speed_frac"))
        self.incap_hold = float(g("incapacitated_hold_s"))

        self.position = None
        self.env = None
        self.sys_state = None
        self.was_unsafe = False
        self.lost = False
        self.loss_clear_since = None
        self.incap_since = None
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
        self.get_logger().info(
            f"attribution running, channels={'|'.join(self.channels)}, "
            f"saturated_gate={self.saturated_gate}"
        )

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
                f"s={risk.s:7.1f} seg={risk.segment:3d} -> {self.name_of(state)}: {reason}"
            )

    def classify(self, p, risk, now):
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
        # to the disturbance, not to v_mem. The safety event is still counted
        # by racing_measurement either way.
        loss, reason = self.check_loss_of_control(p, risk, now)
        if loss:
            # UNSAFE, not a separate state: a crash is real evidence that the
            # commanded speed was too high here. The flag rides alongside so
            # speed_optimizer can settle the lap early.
            return Attribution.UNSAFE, reason, True

        learning_risk = self.learning_risk_max(risk)
        if self.check_unsafe(learning_risk):
            return Attribution.UNSAFE, f"learning_risk={learning_risk:.2f}", False

        if self.saturated_gate:
            stability = (
                float(risk.r_stability) if "stability" in self.channels else 0.0
            )
            saturated, reason = self.check_saturated(risk, now, stability)
            if saturated:
                return Attribution.SATURATED, reason, False
        else:
            self.saturation_since = None

        return Attribution.VALID, f"clean, learning_risk={learning_risk:.2f}", False

    def learning_risk_max(self, risk):
        """Maximum over the channels this arm lets the learner see."""
        return max(float(getattr(risk, f"r_{name}")) for name in self.channels)

    def check_transient(self, p, now):
        """Binding now, or still recovering from a constraint that just cleared.

        The recovery window matters as much as the binding window: when a
        constraint clears, the car is far below v_mem and accelerating at full
        throttle, which is precisely the SATURATED signature. Without this,
        every segment downstream of every disturbance is mislabelled.
        """
        if self.env is not None and bool(self.env.binding):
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
        """The car has stopped racing the track: spun, sliding or incapacitated.

        None of the risk channels describes a car travelling backwards at full
        opposite lock, so that case needs its own test. The condition latches:
        during a spin the sideslip angle sweeps the whole circle, so an
        instantaneous threshold drops out every time the car rotates past
        straight. Once lost, stay lost until the car is demonstrably driving.
        """
        spinning = abs(risk.beta) > self.spin_beta or (
            abs(risk.yaw_rate) > self.spin_yaw_rate and p.speed > 1.0
        )

        # Speed collapsed to a fraction of the command, throttle pinned.
        # Distinct from SATURATED: a saturated car is still travelling fast and
        # merely cannot reach the target. A car doing 5 m/s when asked for 53
        # is not saturated, it is wrecked.
        incapacitated = False
        if (
            p.v_cmd_now > 1.0
            and p.speed < self.incap_frac * p.v_cmd_now
            and risk.throttle_frac >= self.throttle_sat
        ):
            if self.incap_since is None:
                self.incap_since = now
            incapacitated = (now - self.incap_since).nanoseconds * 1e-9 >= self.incap_hold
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

        # Latched. Clear only once the car points where it is going and has
        # recovered a sensible fraction of the commanded speed, held a while.
        recovered = (
            abs(risk.beta) < self.recover_beta
            and p.speed > self.recover_frac * max(p.v_cmd_now, 1.0)
        )
        if recovered:
            if self.loss_clear_since is None:
                self.loss_clear_since = now
            if (now - self.loss_clear_since).nanoseconds * 1e-9 >= self.loss_clear_hold:
                self.lost = False
                self.loss_clear_since = None
                self.get_logger().info(
                    f"control recovered at s={p.s:.0f}, resuming normal attribution"
                )
                return False, ""
        else:
            self.loss_clear_since = None
        return True, f"recovering from loss of control, v={p.speed:.1f}/{p.v_cmd_now:.0f}"

    def check_unsafe(self, learning_risk):
        """Hysteresis on entry and exit.

        With sensor noise a bare threshold chatters and fragments the segment
        labels, which then fragments the memory update.
        """
        if self.was_unsafe:
            self.was_unsafe = learning_risk > self.unsafe_off
        else:
            self.was_unsafe = learning_risk > self.unsafe_on
        return self.was_unsafe

    def check_saturated(self, risk, now, stability_risk):
        """Full throttle, persistent shortfall, but the car is still stable."""
        candidate = (
            risk.throttle_frac >= self.throttle_sat
            and risk.speed_error > self.speed_error_th
            and stability_risk < self.stability_ok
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
