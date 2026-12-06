"""Owns v_mem(s). The only node allowed to modify speed memory.

Two learners, selected with ``update_rule``:

* ``risk_adaptive`` -- :mod:`risk_adaptive` updates the speed memory directly
  from normalised risk evidence, through :mod:`gates` and :mod:`projection`.
* ``alim_fuzzy``    -- :mod:`alim` learns a local acceleration limit and
  regenerates the profile with its own planner. It shares the incident ceiling
  and the one-sided feasibility projection, but not the smoothing or the
  acceleration-limit stage.

Memory is written once per lap at the lap boundary, never mid-lap: updating
while the car is inside the segment being learned about confounds the evidence
and makes results depend on where the lap happened to start. The exception is a
crash, which never reaches a lap boundary, so the lap is settled early.

The learning model is deliberately model-free: no tyre identification, no
bicycle model, no physical acceleration envelope. What is learned is the
maximum practically usable speed of the closed-loop system at each location.
"""

import json
import math
import os

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from l2l_msgs.msg import Attribution, MemoryUpdate, RiskReport, SpeedProfile, TrackPosition

from . import gates, projection, risk_adaptive
from .alim import update_acceleration_limits, velocity_profile_from_alim
from .stability_guard import (
    impose_local_speed_cap,
    local_speed_cap,
    stability_severity,
)

RULES = ("risk_adaptive", "alim_fuzzy")

# Per-segment evidence kept for the lap snapshot. Channel maxima are taken
# independently over the lap rather than at the instant r_max peaked: the max
# over time of r_max equals the max over channels of these, so the file stays
# self-consistent, and a channel that peaked elsewhere in the segment is
# exactly what diagnosis needs to see.
CHANNEL_FIELDS = (
    "r_tracking", "r_boundary", "r_stability", "r_actuator", "r_feasibility",
    "throttle_frac", "brake_frac",
)
SIGNED_FIELDS = ("beta", "yaw_rate", "speed_error")


class OptimizerNode(Node):

    def __init__(self):
        super().__init__("speed_optimizer")
        p = self.declare_parameter

        p("update_rule", "risk_adaptive")
        p("run_dir", "")
        p("track_name", "")

        # --- memory bounds and shared projection ------------------------
        p("v_min_mps", 5.0)
        p("v_max_mps", 75.0)
        p("a_max_mps2", 8.0)
        p("lambda_smooth", 0.2)
        p("smooth_iterations", 3)
        p("post_envelope_kinematic_projection", False)
        p("incident_speed_ceiling_file", "")

        # --- initial profile -------------------------------------------
        p("initial_speed_mps", 10.0)
        p("initial_profile_curvature_accel_mps2", 0.0)
        p("initial_profile_speed_cap_mps", 0.0)

        # --- learning gates --------------------------------------------
        p("learning_gates_enabled", True)
        p("pre_event_buffer_m", 50.0)
        p("saturated_soft_cap", True)
        p("crash_settle_s", 3.0)

        # --- risk-adaptive learner -------------------------------------
        p("risk_channels_for_learning", ",".join(risk_adaptive.CHANNELS))
        p("risk_adaptive_target", 0.50)
        p("risk_adaptive_epsilon", 0.02)
        p("risk_adaptive_log_gain", 0.15)
        p("risk_adaptive_low_risk_log_gain", 0.15)
        p("risk_adaptive_low_risk_threshold", 0.20)
        p("risk_adaptive_lateral_target_m", 0.75)
        p("risk_adaptive_lateral_min_samples", 8)
        p("risk_adaptive_min_samples", 8)
        p("risk_adaptive_tracking_trend_gate_m", 0.02)
        p("risk_adaptive_recovery_mps", 2.5)
        p("risk_adaptive_severe_uses_peak", True)

        # --- ALIM baseline ---------------------------------------------
        p("alim_initial_mps2", 8.0)
        p("alim_min_mps2", 1.0)
        p("alim_max_mps2", 17.0)
        p("alim_a1", 4.5)
        p("alim_a2", 0.2666666667)
        p("alim_learning_gain", 1.0)
        p("alim_error_scale", 1.0)
        p("alim_buffer_s", 0.35)
        p("alim_steering_ratio", 15.015)
        p("alim_learning_start_lap", 2)
        p("alim_min_samples", 8)
        p("alim_use_attribution_gate", False)

        # --- runtime stability governor --------------------------------
        p("stability_guard_enabled", False)
        p("stability_guard_risk_threshold", 0.18)
        p("stability_guard_min_speed_mps", 15.0)
        p("stability_guard_start_distance_m", 16.0)
        p("stability_guard_horizon_m", 48.0)
        p("stability_guard_base_factor", 0.92)
        p("stability_guard_max_reduction", 0.20)

        g = lambda name: self.get_parameter(name).value

        self.rule = str(g("update_rule"))
        if self.rule not in RULES:
            raise ValueError(f"update_rule must be one of {RULES}; got {self.rule!r}")
        self.run_dir = str(g("run_dir"))
        self.track_name = str(g("track_name")).strip().lower()

        self.v_min = float(g("v_min_mps"))
        self.v_max = float(g("v_max_mps"))
        self.a_max = float(g("a_max_mps2"))
        self.lambda_smooth = float(g("lambda_smooth"))
        self.smooth_iters = int(g("smooth_iterations"))
        self.post_envelope = bool(g("post_envelope_kinematic_projection"))
        self.ceiling_file = str(g("incident_speed_ceiling_file"))

        self.initial_speed = float(g("initial_speed_mps"))
        self.initial_curvature_accel = max(0.0, float(g("initial_profile_curvature_accel_mps2")))
        self.initial_speed_cap = max(0.0, float(g("initial_profile_speed_cap_mps")))

        self.gates_enabled = bool(g("learning_gates_enabled"))
        self.pre_buffer_m = float(g("pre_event_buffer_m"))
        self.soft_cap = bool(g("saturated_soft_cap"))
        self.crash_settle_s = float(g("crash_settle_s"))

        self.channels = risk_adaptive.parse_channels(g("risk_channels_for_learning"))
        self.ra_target = max(1e-6, float(g("risk_adaptive_target")))
        self.ra_epsilon = max(1e-6, float(g("risk_adaptive_epsilon")))
        self.ra_gain = max(0.0, float(g("risk_adaptive_log_gain")))
        self.ra_low_gain = max(self.ra_gain, float(g("risk_adaptive_low_risk_log_gain")))
        self.ra_low_threshold = min(
            self.ra_target - 1e-6, max(0.0, float(g("risk_adaptive_low_risk_threshold")))
        )
        self.ra_lateral_target = max(1e-6, float(g("risk_adaptive_lateral_target_m")))
        self.ra_lateral_min_samples = max(1, int(g("risk_adaptive_lateral_min_samples")))
        self.ra_min_samples = max(1, int(g("risk_adaptive_min_samples")))
        self.ra_trend_gate = max(0.0, float(g("risk_adaptive_tracking_trend_gate_m")))
        self.ra_recovery = max(0.0, float(g("risk_adaptive_recovery_mps")))
        self.ra_severe_uses_peak = bool(g("risk_adaptive_severe_uses_peak"))

        self.alim_initial = float(g("alim_initial_mps2"))
        self.alim_min = float(g("alim_min_mps2"))
        self.alim_max = float(g("alim_max_mps2"))
        self.alim_a1 = float(g("alim_a1"))
        self.alim_a2 = float(g("alim_a2"))
        self.alim_gain = float(g("alim_learning_gain"))
        self.alim_error_scale = max(0.0, float(g("alim_error_scale")))
        self.alim_buffer_s = max(0.0, float(g("alim_buffer_s")))
        self.alim_steering_ratio = max(1.0, float(g("alim_steering_ratio")))
        self.alim_start_lap = max(0, int(g("alim_learning_start_lap")))
        self.alim_min_samples = max(1, int(g("alim_min_samples")))
        self.alim_use_gate = bool(g("alim_use_attribution_gate"))

        self.guard_enabled = bool(g("stability_guard_enabled"))
        self.guard_threshold = min(1.0, max(0.0, float(g("stability_guard_risk_threshold"))))
        self.guard_min_speed = max(0.0, float(g("stability_guard_min_speed_mps")))
        self.guard_start_m = max(0.0, float(g("stability_guard_start_distance_m")))
        self.guard_horizon_m = max(0.0, float(g("stability_guard_horizon_m")))
        self.guard_base_factor = min(1.0, max(0.5, float(g("stability_guard_base_factor"))))
        self.guard_max_reduction = min(0.5, max(0.0, float(g("stability_guard_max_reduction"))))

        # --- geometry and memory ---------------------------------------
        self.v_mem = None
        self.curvature = None
        self.segment_length = None
        self.n_segments = None
        self.track_length = None
        self.lap = None
        self.incident_ceiling = None

        # --- per-lap accumulators --------------------------------------
        self.state_seen = {}
        self.loss_segments = set()
        self.risk_samples = {}
        self.peak_risk = {}
        self.risk_detail = {}
        self.lateral_samples = []
        self.max_speed_seen = {}
        self.alim_samples = []
        self.current_steering_deg = 0.0
        self.current_speed_mps = 0.0

        # --- carried between laps --------------------------------------
        self.previous_lateral_p95 = {}
        self.alim_limits = None
        self.guard_ceilings = None
        self.guard_segments = set()
        self.loss_since = None
        self.crash_frozen = False

        # --- last-update diagnostics for the lap snapshot --------------
        self.decisions = {}
        self.stage = {}
        self.alim_before = []
        self.alim_delta = []
        self.alim_rms_e = {}
        self.alim_max_e = {}
        self.alim_max_steer = {}

        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
        )
        self.create_subscription(SpeedProfile, "/l2l/speed_profile", self.on_profile, latched)
        self.create_subscription(TrackPosition, "/l2l/track_position", self.on_position, 10)
        self.create_subscription(RiskReport, "/l2l/risk", self.on_risk, 10)
        self.create_subscription(Attribution, "/l2l/attribution", self.on_attribution, 10)
        self.pub_profile = self.create_publisher(
            SpeedProfile, "/l2l/speed_profile_update", latched
        )
        self.pub_update = self.create_publisher(MemoryUpdate, "/l2l/memory_update", 10)

        self.get_logger().info(
            f"speed_optimizer running, rule={self.rule}, "
            f"channels={'|'.join(self.channels)}, gates={self.gates_enabled}"
        )

    # ------------------------------------------------------------------
    # geometry and initial profile
    # ------------------------------------------------------------------

    def on_profile(self, msg):
        """Adopt geometry and the starting profile from racing_reference."""
        if self.v_mem is not None:
            return
        self.n_segments = len(msg.v_mem)
        self.segment_length = float(msg.segment_length_m)
        self.track_length = float(msg.track_length)
        self.v_mem = [float(v) for v in msg.v_mem]
        self.curvature = [abs(float(k)) for k in msg.curvature]
        self.guard_ceilings = [self.v_max] * self.n_segments
        self.load_incident_ceiling()

        # Both learners seed the same way: a curvature-feasible profile from a
        # constant lateral acceleration, capped on the straights. A uniform
        # speed would be unsafe wherever a corner needs less.
        publish_initial = False
        if self.rule == "alim_fuzzy":
            self.alim_limits = [self.alim_initial] * self.n_segments
            if len(self.curvature) == self.n_segments:
                self.v_mem = velocity_profile_from_alim(
                    self.alim_limits, self.curvature, self.segment_length, v_max=self.v_max
                )
                publish_initial = True
        elif self.initial_curvature_accel > 0.0 and len(self.curvature) == self.n_segments:
            cap = self.initial_speed_cap or self.initial_speed
            self.v_mem = velocity_profile_from_alim(
                [self.initial_curvature_accel] * self.n_segments,
                self.curvature, self.segment_length, v_max=self.v_max,
                speed_ceiling=[min(self.v_max, max(self.v_min, cap))] * self.n_segments,
            )
            publish_initial = True

        self.v_mem = projection.apply_ceiling(self.v_mem, self.incident_ceiling)
        if self.post_envelope:
            self.v_mem = projection.project_downward(
                self.v_mem, a_max=self.a_max, ds=self.segment_length
            )
        if publish_initial:
            self.publish_profile(self.v_mem, lap=int(msg.lap))
        self.get_logger().info(
            f"adopted profile: {self.n_segments} segments at {self.segment_length:.2f} m"
        )

    def load_incident_ceiling(self):
        """Load an optional, geometry-checked local upper envelope for memory."""
        if not self.ceiling_file:
            self.incident_ceiling = None
            return
        path = os.path.expanduser(self.ceiling_file)
        with open(path, "r", encoding="utf-8") as handle:
            data = json.load(handle)
        caps = data.get("caps_mps")
        if not isinstance(caps, list) or len(caps) != self.n_segments:
            raise ValueError(f"incident ceiling must hold {self.n_segments} caps")
        name = str(data.get("track_name", "")).strip().lower()
        if self.track_name and name != self.track_name:
            raise ValueError(f"incident ceiling track {name!r} != active {self.track_name!r}")
        ds = float(data.get("segment_length_m", float("nan")))
        length = float(data.get("track_length_m", float("nan")))
        if not math.isfinite(ds) or abs(ds - self.segment_length) > 1e-3:
            raise ValueError(f"incident ceiling segment length {ds} != {self.segment_length}")
        if not math.isfinite(length) or abs(length - self.track_length) > 0.1:
            raise ValueError(f"incident ceiling track length {length} != {self.track_length}")
        clean = []
        for i, value in enumerate(caps):
            value = float(value)
            if not math.isfinite(value) or not self.v_min <= value <= self.v_max:
                raise ValueError(f"incident ceiling segment {i} has invalid cap {value}")
            clean.append(value)
        self.incident_ceiling = clean
        active = sum(1 for v in clean if v < self.v_max - 1e-6)
        self.get_logger().info(f"loaded incident ceiling {path}: {active} constrained segments")

    # ------------------------------------------------------------------
    # evidence
    # ------------------------------------------------------------------

    def on_risk(self, msg):
        self.current_steering_deg = abs(float(msg.steering_angle_deg))
        seg = int(msg.segment)

        learning_risk = risk_adaptive.channel_max(msg, self.channels)
        self.risk_samples.setdefault(seg, []).append(learning_risk)
        self.peak_risk[seg] = max(self.peak_risk.get(seg, 0.0), learning_risk)

        acc = self.risk_detail.get(seg)
        if acc is None:
            acc = self.risk_detail[seg] = dict.fromkeys(CHANNEL_FIELDS + SIGNED_FIELDS, 0.0)
            acc["samples"] = 0
            acc["r_max_peak"] = 0.0
        acc["samples"] += 1
        acc["r_max_peak"] = max(acc["r_max_peak"], float(msg.r_max))
        for name in CHANNEL_FIELDS:
            acc[name] = max(acc[name], float(getattr(msg, name)))
        for name in SIGNED_FIELDS:
            acc[name] = max(acc[name], abs(float(getattr(msg, name))))

        self.apply_stability_guard(msg, seg)

    def on_attribution(self, msg):
        seg = int(msg.segment)
        self.state_seen[seg] = gates.merge_state(self.state_seen.get(seg), int(msg.state))
        if bool(msg.loss_of_control):
            self.loss_segments.add(seg)
        self.track_loss_of_control(msg)

    def on_position(self, msg):
        if self.v_mem is None:
            return
        seg = int(msg.segment)
        self.current_speed_mps = max(0.0, float(msg.speed))
        self.max_speed_seen[seg] = max(self.max_speed_seen.get(seg, 0.0), float(msg.speed))

        if self.lap is None:
            self.lap = int(msg.lap)
            return
        if int(msg.lap) != self.lap:
            if self.crash_frozen:
                # The lap this crossing closes is all post-crash garbage.
                self.lap = int(msg.lap)
                self.clear_accumulators()
                return
            self.apply_update(int(msg.lap))
        self.lateral_samples.append((seg, abs(float(msg.lateral_m))))
        if self.rule == "alim_fuzzy" and bool(msg.lap_valid):
            self.alim_samples.append((
                float(msg.s), float(msg.speed), abs(float(msg.lateral_m)),
                self.current_steering_deg / self.alim_steering_ratio,
            ))

    def track_loss_of_control(self, msg):
        """Settle the lap early when the car has crashed, then freeze learning.

        Writing only at the lap boundary is right while the car is racing. A
        crashed car never reaches the boundary, so that rule would discard the
        lap that mattered most and let the next run enter the same corner at
        the same speed. Everything after the crash describes nothing.
        """
        now = self.get_clock().now()
        if not msg.loss_of_control:
            if self.crash_frozen:
                self.crash_frozen = False
                self.clear_accumulators()
                self.get_logger().info("control recovered; learning resumes next lap")
            self.loss_since = None
            return
        if self.crash_frozen or self.v_mem is None:
            return
        if self.loss_since is None:
            self.loss_since = now
            return
        held = (now - self.loss_since).nanoseconds * 1e-9
        if held < self.crash_settle_s:
            return
        self.get_logger().error(
            f"loss of control held {held:.1f}s at segment {msg.segment} "
            f"({msg.reason}); settling lap {self.lap} early and freezing"
        )
        self.apply_update(self.lap, trigger="loss_of_control")
        self.crash_frozen = True
        self.loss_since = None

    def clear_accumulators(self):
        self.state_seen.clear()
        self.loss_segments.clear()
        self.risk_samples.clear()
        self.peak_risk.clear()
        self.risk_detail.clear()
        self.lateral_samples.clear()
        self.max_speed_seen.clear()
        self.alim_samples.clear()

    # ------------------------------------------------------------------
    # runtime stability governor
    # ------------------------------------------------------------------

    def apply_stability_guard(self, msg, seg):
        """Cap upcoming speeds before sideslip becomes a spin.

        An execution-layer intervention, not part of either learner -- but the
        capped profile is written into memory, and the lap boundary clears only
        the ceiling array. See :mod:`stability_guard`.
        """
        if (
            not self.guard_enabled
            or self.v_mem is None
            or self.guard_ceilings is None
            or self.current_speed_mps < self.guard_min_speed
            or not 0 <= seg < self.n_segments
        ):
            return
        severity = stability_severity(msg.r_stability, msg.yaw_rate)
        if severity < self.guard_threshold:
            return
        cap = local_speed_cap(
            self.current_speed_mps, severity,
            base_factor=self.guard_base_factor, max_reduction=self.guard_max_reduction,
        )
        start = seg + int(math.ceil(self.guard_start_m / self.segment_length))
        caps = impose_local_speed_cap(
            self.guard_ceilings, start, cap, self.segment_length,
            horizon_m=self.guard_horizon_m,
        )
        if not any(new < old - 0.25 for new, old in zip(caps, self.guard_ceilings)):
            return
        self.guard_ceilings = caps

        if self.rule == "alim_fuzzy" and self.alim_limits is not None and self.curvature:
            profile = velocity_profile_from_alim(
                self.alim_limits, self.curvature, self.segment_length,
                v_max=self.v_max, speed_ceiling=self.guard_ceilings,
            )
        else:
            profile = [min(v, c) for v, c in zip(self.v_mem, caps)]
        profile = projection.apply_ceiling(profile, self.incident_ceiling)
        if self.post_envelope:
            profile = projection.project_downward(
                profile, a_max=self.a_max, ds=self.segment_length
            )
        self.v_mem = profile
        self.publish_profile(profile, lap=int(self.lap or 0))
        if seg not in self.guard_segments:
            self.guard_segments.add(seg)
            self.get_logger().warn(
                f"stability guard at segment {seg}: severity={severity:.2f}, "
                f"speed={self.current_speed_mps:.1f} m/s, local cap={cap:.1f} m/s"
            )

    # ------------------------------------------------------------------
    # the lap-boundary update
    # ------------------------------------------------------------------

    def apply_update(self, new_lap, trigger="lap_boundary"):
        before = list(self.v_mem)
        states = [self.state_seen.get(i, gates.WARMUP) for i in range(self.n_segments)]
        self.decisions = {}
        self.stage = {}

        if self.rule == "alim_fuzzy":
            after = self.update_alim(before, states)
            message = f"A_lim mean={sum(self.alim_limits) / len(self.alim_limits):.2f} m/s2"
        else:
            after = self.update_risk_adaptive(before, states)
            message = f"{len(self.decisions)} segments decided"

        changed = sum(1 for a, b in zip(before, after) if abs(a - b) > 1e-6)
        self.v_mem = after
        if self.guard_ceilings is not None:
            self.guard_ceilings = [self.v_max] * self.n_segments
            self.guard_segments.clear()
        self.publish(before, after, states, trigger)

        counts = {}
        for s in states:
            counts[gates.NAMES.get(s, "?")] = counts.get(gates.NAMES.get(s, "?"), 0) + 1
        self.get_logger().info(
            f"lap {self.lap} -> {new_lap} [{trigger}]: {changed}/{self.n_segments} "
            f"segments changed, v_mem mean {sum(before) / len(before):.2f} -> "
            f"{sum(after) / len(after):.2f} m/s | {message} | "
            + " ".join(f"{k}={v}" for k, v in sorted(counts.items()))
        )
        self.persist(new_lap, before, states)
        self.lap = new_lap
        self.clear_accumulators()

    def update_risk_adaptive(self, before, states):
        """RA: decide, gate, project, then re-impose the gate decision.

        Each stage's net change is recorded so that a stored-velocity change
        can be attributed to the learner or to the projection operators.
        """
        require_valid = self.gates_enabled
        _, local_lateral = risk_adaptive.lateral_statistics(
            self.lateral_samples, states,
            n_segments=self.n_segments, min_samples=self.ra_lateral_min_samples,
            require_valid=require_valid,
        )
        self.decisions = risk_adaptive.evaluate(
            self.risk_samples, local_lateral, self.previous_lateral_p95, states,
            target=self.ra_target, epsilon=self.ra_epsilon,
            nominal_gain=self.ra_gain, low_risk_gain=self.ra_low_gain,
            low_risk_threshold=self.ra_low_threshold,
            lateral_target=self.ra_lateral_target,
            trend_gate_m=self.ra_trend_gate, min_samples=self.ra_min_samples,
            require_valid=require_valid,
        )
        # A segment missing from this lap cannot reuse stale trend evidence.
        self.previous_lateral_p95 = dict(local_lateral)

        raw = [
            v + risk_adaptive.raw_step(
                v, self.decisions.get(i),
                peak_risk=self.peak_risk.get(i, 0.0),
                recovery_mps=self.ra_recovery,
                severe_uses_peak=self.ra_severe_uses_peak,
            )
            for i, v in enumerate(before)
        ]

        if self.gates_enabled:
            gated = gates.apply_write_gate(
                before, raw, states,
                max_speed_seen=self.max_speed_seen, segment_length=self.segment_length,
                pre_buffer_m=self.pre_buffer_m, soft_cap=self.soft_cap,
            )
        else:
            gated = list(raw)

        frozen = gates.frozen_mask(states)
        smoothed = projection.smooth(
            gated, lam=self.lambda_smooth, iterations=self.smooth_iters, frozen=frozen
        )
        limited = projection.limit_acceleration(
            smoothed, a_max=self.a_max, ds=self.segment_length, frozen=frozen
        )

        if self.gates_enabled:
            may_rise = {
                i for i, d in self.decisions.items() if d.below_target and not d.trend_gated
            }
            bounded = gates.clamp_after_projection(
                before, limited, states, frozen,
                v_min=self.v_min, v_max=self.v_max, may_rise=may_rise,
            )
        else:
            bounded = [
                before[i] if frozen[i] else min(max(v, self.v_min), self.v_max)
                for i, v in enumerate(limited)
            ]

        after = projection.apply_ceiling(bounded, self.incident_ceiling)
        if self.post_envelope:
            after = projection.project_downward(
                after, a_max=self.a_max, ds=self.segment_length, frozen=frozen
            )

        self.stage = {
            "raw": [a - b for a, b in zip(raw, before)],
            "gated": [a - b for a, b in zip(gated, before)],
            "projected": [a - b for a, b in zip(limited, before)],
            "final": [a - b for a, b in zip(after, before)],
        }
        return after

    def update_alim(self, before, states):
        """ALIM: update A_lim from delayed evidence, then regenerate the profile.

        Samples are shifted backwards by the feedback delay using measured
        speed. The profile comes from ALIM's own planner, so it does not pass
        through the smoothing or acceleration-limit stages.
        """
        if self.alim_limits is None:
            self.alim_limits = [self.alim_initial] * self.n_segments
        self.alim_before = list(self.alim_limits)
        self.alim_delta = [0.0] * self.n_segments
        self.alim_rms_e, self.alim_max_e, self.alim_max_steer = {}, {}, {}

        if self.lap >= self.alim_start_lap and self.curvature and self.alim_samples:
            n = self.n_segments
            count, sum_sq, max_e, max_steer = [0] * n, [0.0] * n, [0.0] * n, [0.0] * n
            for s, speed, error, steer in self.alim_samples:
                target_s = (s - max(0.0, speed) * self.alim_buffer_s) % self.track_length
                t = int(target_s / self.segment_length) % n
                count[t] += 1
                sum_sq[t] += error * error
                max_e[t] = max(max_e[t], error)
                max_steer[t] = max(max_steer[t], steer)
            rms = [math.sqrt(sum_sq[i] / count[i]) if count[i] else 0.0 for i in range(n)]

            candidate = update_acceleration_limits(
                self.alim_limits,
                [v * self.alim_error_scale for v in rms],
                [v * self.alim_error_scale for v in max_e],
                max_steer,
                a1=self.alim_a1, a2=self.alim_a2,
                min_accel=self.alim_min, max_accel=self.alim_max,
                learning_gain=self.alim_gain,
            )
            for i in range(n):
                if count[i] < self.alim_min_samples:
                    candidate[i] = self.alim_limits[i]
                    continue
                self.alim_rms_e[i] = rms[i]
                self.alim_max_e[i] = max_e[i]
                self.alim_max_steer[i] = max_steer[i]
                delta = candidate[i] - self.alim_limits[i]
                # Optional project-specific write gate. The published fuzzy law
                # uses lateral error and steering directly and adds no discrete
                # attribution veto, so this is off for the reported runs.
                if self.alim_use_gate and states[i] != gates.VALID:
                    delta = min(0.0, delta) if states[i] == gates.UNSAFE else 0.0
                candidate[i] = min(
                    max(self.alim_limits[i] + delta, self.alim_min), self.alim_max
                )
                self.alim_delta[i] = candidate[i] - self.alim_limits[i]
            self.alim_limits = candidate

        if not self.curvature or len(self.curvature) != self.n_segments:
            self.get_logger().error("ALIM needs curvature on SpeedProfile; holding v_mem")
            return list(before)

        profile = velocity_profile_from_alim(
            self.alim_limits, self.curvature, self.segment_length, v_max=self.v_max
        )
        after = [min(max(v, self.v_min), self.v_max) for v in profile]
        after = projection.apply_ceiling(after, self.incident_ceiling)
        if self.post_envelope:
            after = projection.project_downward(
                after, a_max=self.a_max, ds=self.segment_length
            )
        return after

    # ------------------------------------------------------------------
    # output
    # ------------------------------------------------------------------

    def publish_profile(self, profile, *, lap):
        msg = SpeedProfile()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.lap = int(lap)
        msg.segment_length_m = float(self.segment_length)
        msg.track_length = float(self.segment_length * self.n_segments)
        msg.v_mem = [float(v) for v in profile]
        msg.v_cmd = [float(v) for v in profile]
        msg.curvature = list(self.curvature or [])
        self.pub_profile.publish(msg)

    def publish(self, before, after, states, trigger):
        self.publish_profile(after, lap=int(self.lap))
        update = MemoryUpdate()
        update.header.stamp = self.get_clock().now().to_msg()
        update.lap = int(self.lap)
        update.update_rule = self.rule
        update.trigger = trigger
        update.v_mem_before = [float(v) for v in before]
        update.v_mem_after = [float(v) for v in after]
        update.state_per_segment = [int(s) for s in states]
        if self.rule == "alim_fuzzy" and self.alim_limits is not None:
            update.a_lim_before_mps2 = [float(v) for v in self.alim_before]
            update.a_lim_after_mps2 = [float(v) for v in self.alim_limits]
            update.a_lim_delta_mps2 = [float(v) for v in self.alim_delta]
        self.pub_update.publish(update)

    def persist(self, lap, before, states):
        """Snapshot memory and the evidence behind it at every lap boundary.

        The row carries why each write happened, not just its result. Segments
        the car did not traverse are written with empty risk fields rather than
        zeros: zero risk and no evidence are opposite claims.
        """
        if not self.run_dir:
            return
        directory = os.path.join(os.path.expanduser(self.run_dir), "v_mem")
        os.makedirs(directory, exist_ok=True)

        columns = [
            "segment", "v_mem_before", "v_mem_after", "incident_ceiling_mps",
            "state", "samples", "r_max_peak",
        ] + list(CHANNEL_FIELDS) + [
            "beta_abs_max_rad", "yaw_rate_abs_max_radps", "speed_error_abs_max_mps",
            "v_achieved_mps",
        ]
        if self.rule == "alim_fuzzy":
            columns += [
                "a_lim_before_mps2", "a_lim_after_mps2", "a_lim_delta_mps2",
                "alim_rms_lateral_m", "alim_max_abs_lateral_m", "alim_max_steering_deg",
            ]
        else:
            columns += [
                "learning_channels", "learning_risk_peak", "risk_p95",
                "lateral_p95_m", "lateral_risk", "effective_risk", "gain",
                "lateral_trend_m", "trend_gated", "factor",
                "update_raw_mps", "update_gated_mps",
                "update_projected_mps", "update_final_mps",
            ]

        def num(value, places=6):
            return "" if value is None else f"{value:.{places}f}"

        path = os.path.join(directory, f"lap_{lap:03d}.csv")
        with open(path, "w", encoding="utf-8") as handle:
            handle.write(",".join(columns) + "\n")
            for i, v in enumerate(self.v_mem):
                acc = self.risk_detail.get(i)
                row = [
                    str(i), f"{before[i]:.4f}", f"{v:.4f}",
                    num(self.incident_ceiling[i], 4) if self.incident_ceiling else "",
                    gates.NAMES.get(states[i], "?"),
                    str(acc["samples"]) if acc else "0",
                ]
                if acc is None:
                    row += [""] * (1 + len(CHANNEL_FIELDS) + len(SIGNED_FIELDS))
                else:
                    row.append(f"{acc['r_max_peak']:.4f}")
                    row += [f"{acc[name]:.4f}" for name in CHANNEL_FIELDS]
                    row += [f"{acc[name]:.5f}" for name in SIGNED_FIELDS]
                row.append(num(self.max_speed_seen.get(i), 4))

                if self.rule == "alim_fuzzy":
                    a_before = (
                        self.alim_before[i] if i < len(self.alim_before)
                        else self.alim_limits[i]
                    )
                    row += [
                        f"{a_before:.5f}", f"{self.alim_limits[i]:.5f}",
                        f"{self.alim_delta[i]:.5f}",
                        num(self.alim_rms_e.get(i), 5),
                        num(self.alim_max_e.get(i), 5),
                        num(self.alim_max_steer.get(i), 5),
                    ]
                else:
                    d = self.decisions.get(i)
                    row += [
                        "|".join(self.channels),
                        num(self.peak_risk.get(i)),
                        num(d.risk_p95 if d else None),
                        num(d.lateral_p95 if d else None),
                        num(d.lateral_risk if d else None),
                        num(d.effective_risk if d else None),
                        num(d.gain if d else None),
                        num(d.trend if d else None),
                        ("true" if d.trend_gated else "false") if d else "",
                        num(d.factor if d else None),
                    ] + [
                        num(self.stage[name][i]) if self.stage else ""
                        for name in ("raw", "gated", "projected", "final")
                    ]
                handle.write(",".join(row) + "\n")


def main(args=None):
    rclpy.init(args=args)
    node = OptimizerNode()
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
