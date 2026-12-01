"""Owns v_mem(s). The only node allowed to modify speed memory.

Learning is model-free by design: no tyre friction identification, no bicycle
model, no physical acceleration envelope. It learns the maximum practically
usable speed of the closed-loop system at each track location from repeated
execution evidence.

The raw step only expresses the direction of the feasible boundary:

    v~(i) = v_mem(i) + eta * [1 - r_max(i)]        eta_down > eta_up

The risk baselines and History-Aware candidate live here as ``update_rule`` and
share identical risk and segmentation code, so a reviewer cannot claim the
baseline was built to lose.

Memory is updated once per lap at the lap boundary, never mid-lap: updating
while the car is inside the segment being learned about confounds the evidence
and makes results depend on where the lap happened to start.
"""

import math
import json
import os

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from l2l_msgs.msg import Attribution, MemoryUpdate, RiskReport, SpeedProfile, TrackPosition

from .alimin import fuzzy_acceleration_increment, update_acceleration_limits, velocity_profile_from_alim
from .stability_guard import (
    impose_local_speed_cap,
    local_speed_cap,
    stability_severity,
)
from .risk_censored import (
    barrier_log_step,
    execution_support_weight,
    should_reclassify_as_learning_valid,
    weight_positive_update,
)

# Per-segment risk evidence kept for the lap snapshot. Channel maxima are taken
# independently over the lap rather than at the instant r_max peaked: max over
# time of r_max equals the max over channels of these, so the file stays
# self-consistent, and a channel that peaked elsewhere in the segment is
# exactly what diagnosis needs to see.
RISK_MAX_FIELDS = (
    "r_tracking",
    "r_boundary",
    "r_stability",
    "r_actuator",
    "r_feasibility",
    "throttle_frac",
    "brake_frac",
)
# Signed observations; the magnitude is what carries the risk.
RISK_ABS_FIELDS = ("beta", "yaw_rate", "speed_error")

# Attribution priority when several are seen in one segment during a lap.
PRIORITY = [
    Attribution.WARMUP,
    Attribution.TRANSIENT,
    Attribution.UNSAFE,
    Attribution.SATURATED,
    Attribution.VALID,
]


class OptimizerNode(Node):
    def __init__(self):
        super().__init__("speed_optimizer")

        self.declare_parameter("update_rule", "selective")
        # Separate the raw update law from the memory-write policy so baseline
        # arms can share one optimizer and differ only in attribution handling.
        self.declare_parameter("memory_policy", "auto")
        self.declare_parameter("eta_up", 0.3)
        self.declare_parameter("eta_down", 1.5)
        self.declare_parameter("forgetting_rate", 0.05)
        # History-Aware (M4): valid lap evidence is retained per segment. Missing,
        # transient, warm-up, saturated and unsafe observations never become
        # low-risk evidence.
        self.declare_parameter("history_length", 3)
        self.declare_parameter("history_risk_trend_lambda", 2.0)
        self.declare_parameter("history_speed_error_scale_mps", 1.0)
        self.declare_parameter("history_loc_drop_mps", 1.5)
        self.declare_parameter("history_max_step_up_mps", 1.5)
        self.declare_parameter("history_max_step_down_mps", 5.0)
        # M5 tracking-quality attenuation is a learner preference, not a
        # safety-monitor threshold.
        self.declare_parameter("history_tracking_reference_m", 1.2)
        self.declare_parameter("lambda_smooth", 0.2)
        self.declare_parameter("smooth_iterations", 3)
        self.declare_parameter("a_max_mps2", 8.0)
        self.declare_parameter("v_min_mps", 5.0)
        self.declare_parameter("v_max_mps", 75.0)
        self.declare_parameter("initial_speed_mps", 10.0)
        # Paper baseline: initialize the total acceleration envelope at 8 m/s²,
        # activate fuzzy ILC after two completed laps, then plan speeds from
        # curvature plus forward/backward combined-acceleration integration.
        self.declare_parameter("alim_initial_mps2", 8.0)
        self.declare_parameter("alim_min_mps2", 1.0)
        self.declare_parameter("alim_max_mps2", 17.0)
        self.declare_parameter("alim_a1", 4.5)
        self.declare_parameter("alim_a2", 0.2666666667)
        self.declare_parameter("alim_error_scale", 1.0)
        self.declare_parameter("alim_buffer_s", 0.35)
        # /vehicle_data.steering_wheel_angle is the steering actuator command,
        # while Alp et al.'s fuzzy thresholds are expressed in front road-wheel
        # angle. Convert through the same steering ratio used by the follower.
        self.declare_parameter("alim_steering_ratio", 15.015)
        self.declare_parameter("alim_learning_start_lap", 2)
        self.declare_parameter("alim_min_samples", 8)
        self.declare_parameter("alim_use_attribution_gate", True)
        self.declare_parameter("stability_guard_enabled", False)
        self.declare_parameter("stability_guard_risk_threshold", 0.18)
        self.declare_parameter("stability_guard_min_speed_mps", 15.0)
        self.declare_parameter("stability_guard_start_distance_m", 16.0)
        self.declare_parameter("stability_guard_horizon_m", 48.0)
        self.declare_parameter("stability_guard_base_factor", 0.92)
        self.declare_parameter("stability_guard_max_reduction", 0.20)
        self.declare_parameter("pre_event_buffer_m", 50.0)
        self.declare_parameter("saturated_soft_cap", True)
        self.declare_parameter("run_dir", "")
        self.declare_parameter("incident_speed_ceiling_file", "")
        self.declare_parameter("post_envelope_kinematic_projection", False)
        self.declare_parameter("track_name", "")
        # A crashed lap never reaches the finish line, so waiting for the lap
        # boundary would discard the one lap that had the most to teach.
        self.declare_parameter("crash_settle_s", 3.0)
        # Tracking-aware fast learning candidate: taper upward exploration
        # using the prior valid lap's P95 lateral error.
        self.declare_parameter("tracking_p95_target_m", 0.19)
        self.declare_parameter("tracking_p95_limit_m", 0.24)
        self.declare_parameter("tracking_min_eta_scale", 0.40)
        self.declare_parameter("tracking_local_downshift_limit_m", 0.37)
        self.declare_parameter("tracking_local_downshift_mps", 0.25)
        self.declare_parameter("tracking_local_min_samples", 8)
        # Risk-ratio adaptation has no fixed additive per-lap step ceiling.
        # It uses the prior lap's per-segment P95 r_max as evidence and still
        # passes through the common attribution, smoothing, and accel gates.
        self.declare_parameter("risk_adaptive_target", 0.50)
        self.declare_parameter("risk_adaptive_epsilon", 0.02)
        self.declare_parameter("risk_adaptive_log_gain", 0.15)
        self.declare_parameter("risk_adaptive_low_risk_log_gain", 0.40)
        self.declare_parameter("risk_adaptive_low_risk_threshold", 0.20)
        self.declare_parameter("risk_adaptive_tracking_trend_gate_m", 0.02)
        self.declare_parameter("risk_adaptive_min_samples", 8)
        self.declare_parameter("risk_adaptive_lateral_target_m", 0.24)
        self.declare_parameter("risk_adaptive_use_warmup_lap", False)
        # CSRL maps the dimensionless log-risk residual into an additive speed
        # step. The pilot value is pre-calibrated from E015/E016 update data.
        self.declare_parameter("risk_censored_log_step_mps", 6.9534)
        self.declare_parameter("risk_censored_down_log_step_mps", 6.9534)
        self.declare_parameter("risk_censored_warmup_log_gain", 0.0)
        # Preserve valid negative CSRL updates through smoothing when enabled.
        self.declare_parameter("risk_censored_preserve_downstep", False)
        self.declare_parameter("risk_censored_execution_weighting", False)
        self.declare_parameter("risk_censored_execution_error_scale_mps", 3.0)
        # Optional curvature-aware bootstrap for non-ALIM learners. A uniform
        # initial speed can be unsafe on tracks whose tight corners require a
        # lower speed; this creates a one-time feasible prior while preserving
        # the selected speed as an upper cap on straights.
        self.declare_parameter("initial_profile_curvature_accel_mps2", 0.0)
        self.declare_parameter("initial_profile_speed_cap_mps", 0.0)

        self.rule = str(self.get_parameter("update_rule").value)
        requested_policy = str(self.get_parameter("memory_policy").value)
        if requested_policy == "auto":
            requested_policy = {
                "fixed": "fixed", "naive": "naive", "decay": "decay"
            }.get(self.rule, "selective")
        self.memory_policy = requested_policy
        if self.memory_policy not in ("fixed", "naive", "decay", "selective"):
            raise ValueError(f"unknown memory_policy: {self.memory_policy}")
        self.eta_up = float(self.get_parameter("eta_up").value)
        self.eta_down = float(self.get_parameter("eta_down").value)
        self.forgetting = float(self.get_parameter("forgetting_rate").value)
        self.history_length = max(1, int(self.get_parameter("history_length").value))
        self.history_trend_lambda = max(
            0.0, float(self.get_parameter("history_risk_trend_lambda").value)
        )
        self.history_error_scale = max(
            1e-6, float(self.get_parameter("history_speed_error_scale_mps").value)
        )
        self.history_loc_drop = max(
            0.0, float(self.get_parameter("history_loc_drop_mps").value)
        )
        self.history_max_step_up = max(
            0.0, float(self.get_parameter("history_max_step_up_mps").value)
        )
        self.history_max_step_down = max(
            0.0, float(self.get_parameter("history_max_step_down_mps").value)
        )
        self.history_tracking_reference = max(
            1e-6, float(self.get_parameter("history_tracking_reference_m").value)
        )
        self.lambda_smooth = float(self.get_parameter("lambda_smooth").value)
        self.smooth_iters = int(self.get_parameter("smooth_iterations").value)
        self.a_max = float(self.get_parameter("a_max_mps2").value)
        self.v_min = float(self.get_parameter("v_min_mps").value)
        self.v_max = float(self.get_parameter("v_max_mps").value)
        self.initial_speed = float(self.get_parameter("initial_speed_mps").value)
        self.initial_profile_curvature_accel = max(
            0.0, float(self.get_parameter("initial_profile_curvature_accel_mps2").value)
        )
        self.initial_profile_speed_cap = max(
            0.0, float(self.get_parameter("initial_profile_speed_cap_mps").value)
        )
        self.alim_initial = float(self.get_parameter("alim_initial_mps2").value)
        self.alim_min = float(self.get_parameter("alim_min_mps2").value)
        self.alim_max = float(self.get_parameter("alim_max_mps2").value)
        self.alim_a1 = float(self.get_parameter("alim_a1").value)
        self.alim_a2 = float(self.get_parameter("alim_a2").value)
        self.alim_error_scale = max(0.0, float(self.get_parameter("alim_error_scale").value))
        self.alim_buffer_s = max(0.0, float(self.get_parameter("alim_buffer_s").value))
        self.alim_steering_ratio = max(
            1.0, float(self.get_parameter("alim_steering_ratio").value)
        )
        self.alim_learning_start_lap = max(
            0, int(self.get_parameter("alim_learning_start_lap").value)
        )
        self.alim_min_samples = max(1, int(self.get_parameter("alim_min_samples").value))
        self.alim_use_attribution_gate = bool(
            self.get_parameter("alim_use_attribution_gate").value
        )
        self.stability_guard_enabled = bool(
            self.get_parameter("stability_guard_enabled").value
        )
        self.stability_guard_risk_threshold = min(
            1.0, max(0.0, float(self.get_parameter("stability_guard_risk_threshold").value))
        )
        self.stability_guard_min_speed = max(
            0.0, float(self.get_parameter("stability_guard_min_speed_mps").value)
        )
        self.stability_guard_start_distance = max(
            0.0, float(self.get_parameter("stability_guard_start_distance_m").value)
        )
        self.stability_guard_horizon_m = max(
            0.0, float(self.get_parameter("stability_guard_horizon_m").value)
        )
        self.stability_guard_base_factor = min(
            1.0, max(0.5, float(self.get_parameter("stability_guard_base_factor").value))
        )
        self.stability_guard_max_reduction = min(
            0.5, max(0.0, float(self.get_parameter("stability_guard_max_reduction").value))
        )
        self.pre_buffer_m = float(self.get_parameter("pre_event_buffer_m").value)
        self.soft_cap = bool(self.get_parameter("saturated_soft_cap").value)
        self.run_dir = str(self.get_parameter("run_dir").value)
        self.incident_speed_ceiling_file = str(
            self.get_parameter("incident_speed_ceiling_file").value
        )
        self.post_envelope_kinematic_projection = bool(
            self.get_parameter("post_envelope_kinematic_projection").value
        )
        self.track_name = str(self.get_parameter("track_name").value).strip().lower()
        self.incident_speed_ceiling = None
        self.tracking_p95_target = max(
            0.0, float(self.get_parameter("tracking_p95_target_m").value)
        )
        self.tracking_p95_limit = max(
            self.tracking_p95_target + 1e-6,
            float(self.get_parameter("tracking_p95_limit_m").value),
        )
        self.tracking_min_eta_scale = min(
            1.0, max(0.0, float(self.get_parameter("tracking_min_eta_scale").value))
        )
        self.tracking_eta_scale = 1.0
        self.tracking_p95_lateral = None
        self.lateral_samples = []
        self.tracking_local_downshift_limit = max(
            self.tracking_p95_limit,
            float(self.get_parameter("tracking_local_downshift_limit_m").value),
        )
        self.tracking_local_downshift = max(
            0.0, float(self.get_parameter("tracking_local_downshift_mps").value)
        )
        self.tracking_local_min_samples = max(
            1, int(self.get_parameter("tracking_local_min_samples").value)
        )
        self.segment_tracking_p95 = {}
        self.segment_tracking_scale = {}
        self.segment_tracking_step = {}
        self.risk_adaptive_target = max(
            1e-6, float(self.get_parameter("risk_adaptive_target").value)
        )
        self.risk_adaptive_epsilon = max(
            1e-6, float(self.get_parameter("risk_adaptive_epsilon").value)
        )
        self.risk_adaptive_log_gain = max(
            0.0, float(self.get_parameter("risk_adaptive_log_gain").value)
        )
        self.risk_adaptive_low_risk_log_gain = max(
            self.risk_adaptive_log_gain,
            float(self.get_parameter("risk_adaptive_low_risk_log_gain").value),
        )
        self.risk_adaptive_low_risk_threshold = min(
            self.risk_adaptive_target - 1e-6,
            max(0.0, float(self.get_parameter("risk_adaptive_low_risk_threshold").value)),
        )
        self.risk_adaptive_tracking_trend_gate = max(
            0.0,
            float(self.get_parameter("risk_adaptive_tracking_trend_gate_m").value),
        )
        self.previous_segment_tracking_p95 = {}
        self.risk_adaptive_min_samples = max(
            1, int(self.get_parameter("risk_adaptive_min_samples").value)
        )
        self.risk_adaptive_lateral_target = max(
            1e-6, float(self.get_parameter("risk_adaptive_lateral_target_m").value)
        )
        self.risk_adaptive_use_warmup_lap = bool(
            self.get_parameter("risk_adaptive_use_warmup_lap").value
        )
        self.risk_censored_log_step = max(
            0.0, float(self.get_parameter("risk_censored_log_step_mps").value)
        )
        self.risk_censored_down_log_step = max(
            0.0,
            float(self.get_parameter("risk_censored_down_log_step_mps").value),
        )
        self.risk_censored_warmup_log_gain = max(
            0.0,
            float(self.get_parameter("risk_censored_warmup_log_gain").value),
        )
        self.risk_censored_preserve_downstep = bool(
            self.get_parameter("risk_censored_preserve_downstep").value
        )
        self.risk_censored_execution_weighting = bool(
            self.get_parameter("risk_censored_execution_weighting").value
        )
        self.risk_censored_execution_error_scale_mps = max(
            1e-6,
            float(self.get_parameter("risk_censored_execution_error_scale_mps").value),
        )
        self.risk_samples = {}
        # Cause-separated candidate: retain safety risk independently from the
        # full-throttle speed-feasibility channel. Positive speed error at a
        # pinned throttle is censored tracking evidence, not danger by itself.
        self.risk_censored_safety_samples = {}
        self.risk_censored_feasibility_counts = {}
        self.risk_censored_shortfall_counts = {}
        self.risk_censored_execution_weights = {}
        self.risk_censored_execution_confidence = {}
        self.risk_censored_reclassified = set()
        self.risk_censored_log_residual = {}
        self.risk_censored_step_before_warmup_cap = {}
        self.risk_censored_warmup_step_cap = {}
        self.current_steering_deg = 0.0
        self.alim_samples = []
        self.alim = None
        self.curvature = None
        self.track_length = None
        self.alim_before = []
        self.alim_delta = []
        self.alim_rms_e = {}
        self.alim_max_e = {}
        self.alim_max_steer = {}
        self.alim_increment = {}
        self.risk_adaptive_p95 = {}
        self.risk_adaptive_lateral_p95 = {}
        self.risk_adaptive_lateral_risk = {}
        self.risk_adaptive_effective_risk = {}
        self.risk_adaptive_factor = {}
        self.risk_adaptive_gain = {}
        self.risk_adaptive_tracking_trend = {}
        self.risk_adaptive_trend_gated = set()
        self.risk_adaptive_step = {}

        if self.rule not in (
            "fixed", "naive", "decay", "selective", "history", "history_tracking",
            "tracking_adaptive", "tracking_local_guard", "risk_adaptive",
            "risk_censored", "risk_censored_barrier",
            "alim_fuzzy",
        ):
            raise ValueError(f"unknown update_rule: {self.rule}")

        self.v_mem = None
        self.segment_length = None
        self.n_segments = None
        self.lap = None
        self.current_speed_mps = 0.0
        self.current_segment = None
        self.stability_speed_ceilings = None
        self.stability_guard_segments = set()

        self.crash_settle_s = float(self.get_parameter("crash_settle_s").value)
        self.loss_since = None
        self.crash_frozen = False

        self.worst_risk = {}
        self.state_seen = {}
        self.max_speed_seen = {}
        self.risk_detail = {}
        self.execution_history = {}
        self.history_metrics = {}
        self.loss_segments = set()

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
            f"speed_optimizer running, rule={self.rule} "
            f"eta_up={self.eta_up} eta_down={self.eta_down} "
            f"memory_policy={self.memory_policy}"
        )

    # ------------------------------------------------------------------

    def on_profile(self, msg):
        """Adopt geometry and the starting profile from racing_reference."""
        if self.v_mem is not None:
            return
        self.n_segments = len(msg.v_mem)
        self.segment_length = float(msg.segment_length_m)
        self.v_mem = [float(v) for v in msg.v_mem]
        self.curvature = [abs(float(k)) for k in msg.curvature]
        self.track_length = float(msg.track_length)
        self.stability_speed_ceilings = [self.v_max] * self.n_segments
        self.load_incident_speed_ceiling(msg)
        publish_initial_profile = False
        if self.rule == "alim_fuzzy":
            self.alim = [self.alim_initial] * self.n_segments
            if len(self.curvature) == self.n_segments:
                self.v_mem = velocity_profile_from_alim(
                    self.alim, self.curvature, self.segment_length, v_max=self.v_max
                )
                publish_initial_profile = True
        elif (
            self.initial_profile_curvature_accel > 0.0
            and len(self.curvature) == self.n_segments
        ):
            cap = self.initial_profile_speed_cap or self.initial_speed
            ceiling = [min(self.v_max, max(self.v_min, cap))] * self.n_segments
            self.v_mem = velocity_profile_from_alim(
                [self.initial_profile_curvature_accel] * self.n_segments,
                self.curvature,
                self.segment_length,
                v_max=self.v_max,
                speed_ceiling=ceiling,
            )
            publish_initial_profile = True
        if self.incident_speed_ceiling is not None:
            before_ceiling = list(self.v_mem)
            self.v_mem = self.apply_incident_speed_ceiling(self.v_mem)
            lowered = sum(
                1 for before, after in zip(before_ceiling, self.v_mem)
                if after < before - 1e-6
            )
            self.get_logger().info(
                "incident-derived speed ceiling applied at startup: "
                f"{lowered} segments reduced"
            )
        if self.post_envelope_kinematic_projection:
            self.v_mem = self.project_profile_downward(self.v_mem)
        if publish_initial_profile:
            initial = SpeedProfile()
            initial.header.stamp = self.get_clock().now().to_msg()
            initial.lap = int(msg.lap)
            initial.segment_length_m = float(self.segment_length)
            initial.track_length = float(self.track_length)
            initial.v_mem = [float(v) for v in self.v_mem]
            initial.v_cmd = [float(v) for v in self.v_mem]
            initial.curvature = list(self.curvature)
            self.pub_profile.publish(initial)
        self.get_logger().info(
            f"adopted profile: {self.n_segments} segments at {self.segment_length:.2f} m"
            + (f"; ALIM init={self.alim_initial:.2f} m/s²" if self.rule == "alim_fuzzy" else "")
        )

    def load_incident_speed_ceiling(self, profile_msg):
        """Load an optional, track-geometry-checked local memory ceiling."""
        if not self.incident_speed_ceiling_file:
            self.incident_speed_ceiling = None
            return
        path = os.path.expanduser(self.incident_speed_ceiling_file)
        with open(path, "r", encoding="utf-8") as handle:
            data = json.load(handle)
        caps = data.get("caps_mps")
        if not isinstance(caps, list) or len(caps) != self.n_segments:
            raise ValueError(
                f"incident speed ceiling must contain {self.n_segments} caps; got "
                f"{len(caps) if isinstance(caps, list) else 'non-list'}"
            )
        ds = float(data.get("segment_length_m", float("nan")))
        length = float(data.get("track_length_m", float("nan")))
        ceiling_track = str(data.get("track_name", "")).strip().lower()
        if self.track_name and ceiling_track != self.track_name:
            raise ValueError(
                f"incident ceiling track {ceiling_track!r} does not match "
                f"active track {self.track_name!r}"
            )
        if not math.isfinite(ds) or abs(ds - self.segment_length) > 1e-3:
            raise ValueError(
                f"incident ceiling segment length {ds} does not match "
                f"active track {self.segment_length}"
            )
        if not math.isfinite(length) or abs(length - self.track_length) > 0.1:
            raise ValueError(
                f"incident ceiling track length {length} does not match "
                f"active track {self.track_length}"
            )
        clean = []
        for i, value in enumerate(caps):
            value = float(value)
            if not math.isfinite(value) or not self.v_min <= value <= self.v_max:
                raise ValueError(
                    f"incident ceiling segment {i} has invalid cap {value}; "
                    f"expected [{self.v_min}, {self.v_max}]"
                )
            clean.append(value)
        self.incident_speed_ceiling = clean
        active = [i for i, value in enumerate(clean) if value < self.v_max - 1e-6]
        self.get_logger().info(
            f"loaded incident speed ceiling {path}: {len(active)} constrained "
            f"segments; corridor={data.get('corridor_m')}"
        )

    def apply_incident_speed_ceiling(self, profile):
        if self.incident_speed_ceiling is None:
            return list(profile)
        if len(profile) != len(self.incident_speed_ceiling):
            raise ValueError("incident speed ceiling length differs from profile")
        return [
            min(float(value), float(ceiling))
            for value, ceiling in zip(profile, self.incident_speed_ceiling)
        ]

    def on_risk(self, msg):
        self.current_steering_deg = abs(float(msg.steering_angle_deg))
        seg = int(msg.segment)
        self.worst_risk[seg] = max(self.worst_risk.get(seg, 0.0), float(msg.r_max))
        self.risk_samples.setdefault(seg, []).append(float(msg.r_max))
        if self.rule in ("risk_censored", "risk_censored_barrier"):
            r_safety = max(
                float(msg.r_tracking), float(msg.r_boundary),
                float(msg.r_stability), float(msg.r_actuator),
            )
            self.risk_censored_safety_samples.setdefault(seg, []).append(r_safety)
            if (
                float(msg.r_feasibility) >= 1.0
                and float(msg.throttle_frac) >= 0.95
                and float(msg.speed_error) > 0.0
            ):
                self.risk_censored_feasibility_counts[seg] = (
                    self.risk_censored_feasibility_counts.get(seg, 0) + 1
                )
            if (
                float(msg.throttle_frac) >= 0.95
                and float(msg.speed_error) > 3.0
                and float(msg.r_stability) < 0.8
            ):
                self.risk_censored_shortfall_counts[seg] = (
                    self.risk_censored_shortfall_counts.get(seg, 0) + 1
                )
            self.risk_censored_execution_weights.setdefault(seg, []).append(
                execution_support_weight(
                    msg.speed_error,
                    msg.throttle_frac,
                    self.risk_censored_execution_error_scale_mps,
                )
            )

        acc = self.risk_detail.get(seg)
        if acc is None:
            acc = self.risk_detail[seg] = dict.fromkeys(
                RISK_MAX_FIELDS + RISK_ABS_FIELDS, 0.0
            )
            acc["samples"] = 0
            acc["r_max_sum"] = 0.0
            acc["r_dynamic_sum"] = 0.0
            acc["speed_error_sq_sum"] = 0.0
        acc["samples"] += 1
        acc["r_max_sum"] += float(msg.r_max)
        acc["r_dynamic_sum"] += max(
            float(msg.r_boundary), float(msg.r_stability), float(msg.r_actuator)
        )
        acc["speed_error_sq_sum"] += float(msg.speed_error) ** 2
        for name in RISK_MAX_FIELDS:
            acc[name] = max(acc[name], float(getattr(msg, name)))
        for name in RISK_ABS_FIELDS:
            acc[name] = max(acc[name], abs(float(getattr(msg, name))))

        self.apply_stability_guard(msg, seg)

    def apply_stability_guard(self, msg, seg):
        """Temporarily cap upcoming speeds before sideslip becomes a spin.

        The guard is an execution-layer intervention, distinct from the paper
        learner. A lap boundary clears the temporary cap; the learning update
        then decides whether the local stored profile should change.
        """
        if (
            not self.stability_guard_enabled
            or self.v_mem is None
            or self.stability_speed_ceilings is None
            or self.current_speed_mps < self.stability_guard_min_speed
            or seg < 0
            or seg >= self.n_segments
        ):
            return
        severity = stability_severity(msg.r_stability, msg.yaw_rate)
        if severity < self.stability_guard_risk_threshold:
            return
        cap = local_speed_cap(
            self.current_speed_mps,
            severity,
            base_factor=self.stability_guard_base_factor,
            max_reduction=self.stability_guard_max_reduction,
        )
        caps = impose_local_speed_cap(
            self.stability_speed_ceilings,
            seg + int(math.ceil(self.stability_guard_start_distance / self.segment_length)),
            cap,
            self.segment_length,
            self.stability_guard_horizon_m,
        )
        if not any(new < old - 0.25 for new, old in zip(caps, self.stability_speed_ceilings)):
            return
        self.stability_speed_ceilings = caps
        if self.rule == "alim_fuzzy" and self.alim is not None and self.curvature:
            profile = velocity_profile_from_alim(
                self.alim,
                self.curvature,
                self.segment_length,
                v_max=self.v_max,
                speed_ceiling=self.stability_speed_ceilings,
            )
        else:
            profile = [min(v, cap_v) for v, cap_v in zip(self.v_mem, caps)]
        profile = self.apply_incident_speed_ceiling(profile)
        if self.post_envelope_kinematic_projection:
            profile = self.project_profile_downward(profile)
        self.v_mem = profile
        update = SpeedProfile()
        update.header.stamp = self.get_clock().now().to_msg()
        update.lap = int(self.lap or 0)
        update.segment_length_m = float(self.segment_length)
        update.track_length = float(self.track_length)
        update.v_mem = [float(v) for v in profile]
        update.v_cmd = [float(v) for v in profile]
        update.curvature = list(self.curvature or [])
        self.pub_profile.publish(update)
        if seg not in self.stability_guard_segments:
            self.stability_guard_segments.add(seg)
            self.get_logger().warn(
                f"stability speed guard at segment {seg}: severity={severity:.2f}, "
                f"speed={self.current_speed_mps:.1f} m/s, local cap={cap:.1f} m/s"
            )

    def on_attribution(self, msg):
        seg = int(msg.segment)
        state = int(msg.state)
        current = self.state_seen.get(seg)
        if current is None or PRIORITY.index(state) < PRIORITY.index(current):
            self.state_seen[seg] = state
        if bool(msg.loss_of_control):
            self.loss_segments.add(seg)
        self.track_loss_of_control(msg)

    def track_loss_of_control(self, msg):
        """Settle the lap early when the car has crashed.

        Updating only at the lap boundary is right while the car is racing: a
        mid-lap write changes the reference for a segment the car is still
        inside, which confounds the evidence. A crashed car never reaches the
        boundary at all, so that rule would throw away the lap that mattered
        most and let the next run drive into the same corner at the same speed.

        After settling, learning freezes. Everything the car does while spun or
        being repositioned describes nothing about any segment.
        """
        now = self.get_clock().now()

        if not msg.loss_of_control:
            if self.crash_frozen:
                self.crash_frozen = False
                self.clear_accumulators()
                self.get_logger().info(
                    "control recovered; learning resumes from the next lap"
                )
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
        self.worst_risk.clear()
        self.state_seen.clear()
        self.max_speed_seen.clear()
        self.risk_detail.clear()
        self.loss_segments.clear()
        self.lateral_samples.clear()
        self.segment_tracking_p95.clear()
        self.segment_tracking_scale.clear()
        self.segment_tracking_step.clear()
        self.risk_samples.clear()
        self.risk_censored_safety_samples.clear()
        self.risk_censored_feasibility_counts.clear()
        self.risk_censored_shortfall_counts.clear()
        self.risk_censored_execution_weights.clear()
        self.risk_censored_execution_confidence.clear()
        self.risk_censored_reclassified.clear()
        self.risk_censored_log_residual.clear()
        self.risk_censored_step_before_warmup_cap.clear()
        self.risk_censored_warmup_step_cap.clear()
        self.risk_adaptive_p95.clear()
        self.risk_adaptive_lateral_p95.clear()
        self.risk_adaptive_lateral_risk.clear()
        self.risk_adaptive_effective_risk.clear()
        self.risk_adaptive_factor.clear()
        self.risk_adaptive_gain.clear()
        self.risk_adaptive_tracking_trend.clear()
        self.risk_adaptive_trend_gated.clear()
        self.risk_adaptive_step.clear()
        self.alim_samples.clear()

    def on_position(self, msg):
        if self.v_mem is None:
            return
        seg = int(msg.segment)
        self.current_speed_mps = max(0.0, float(msg.speed))
        self.current_segment = seg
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

    # ------------------------------------------------------------------

    def apply_update(self, new_lap, trigger="lap_boundary"):
        before = list(self.v_mem)
        states = [self.state_seen.get(i, Attribution.WARMUP) for i in range(self.n_segments)]

        # The simulator's initial circuit is labelled WARMUP across every
        # segment, even when it completed normally with dense risk/track
        # telemetry. This opt-in risk-adaptive experiment may use that single
        # completed lap as seed evidence, but only for segments with enough
        # samples. Explicit UNSAFE labels and all other write gates remain in
        # force; crash/telemetry stops never reach this lap-boundary update.
        if (
            self.rule in ("risk_adaptive", "risk_censored", "risk_censored_barrier")
            and self.risk_adaptive_use_warmup_lap
            and trigger == "lap_boundary"
            and self.lap == 0
        ):
            for i, state in enumerate(states):
                if (
                    state == Attribution.WARMUP
                    and len(self.risk_samples.get(i, ())) >= self.risk_adaptive_min_samples
                ):
                    states[i] = Attribution.VALID

        learning_states = list(states)
        if self.rule in ("risk_censored", "risk_censored_barrier"):
            learning_states = self.risk_censored_learning_states(states)
            self.risk_censored_execution_confidence = {
                seg: sum(weights) / len(weights)
                for seg, weights in self.risk_censored_execution_weights.items()
                if weights
            }

        if self.rule == "alim_fuzzy":
            after = self.apply_alim_fuzzy_update(before, states)
            after = self.apply_incident_speed_ceiling(after)
            if self.post_envelope_kinematic_projection:
                after = self.project_profile_downward(after)
            changed = sum(1 for a, b in zip(before, after) if abs(a - b) > 1e-6)
            self.v_mem = after
            if self.stability_speed_ceilings is not None:
                self.stability_speed_ceilings = [self.v_max] * self.n_segments
                self.stability_guard_segments.clear()
            self.publish(before, after, states, trigger)
            self.get_logger().info(
                f"lap {self.lap} -> {new_lap} [ALIM fuzzy]: "
                f"{changed}/{self.n_segments} speed segments changed; "
                f"A_lim mean={sum(self.alim)/len(self.alim):.2f} m/s²"
            )
            self.persist(new_lap, before, states)
            self.lap = new_lap
            self.clear_accumulators()
            return

        self.history_metrics = {}
        if self.rule in (
            "tracking_adaptive", "tracking_local_guard", "risk_adaptive", "history_tracking",
            "risk_censored", "risk_censored_barrier",
        ):
            self.update_tracking_metrics(learning_states)
        if self.rule == "risk_adaptive":
            self.update_risk_adaptive_metrics(states)
        elif self.rule in ("risk_censored", "risk_censored_barrier"):
            self.update_risk_adaptive_metrics(
                learning_states,
                samples_by_segment=self.risk_censored_safety_samples,
                additive_log_update=True,
            )
        if self.rule == "fixed" or self.memory_policy == "fixed":
            after = list(before)
        else:
            if self.rule in ("history", "history_tracking"):
                after = self.history_aware_update(before, states)
            else:
                after = self.raw_update(before, learning_states)
            if self.memory_policy == "selective":
                after = self.apply_gate(before, after, learning_states)
            if self.memory_policy == "decay":
                after = [
                    (1.0 - self.forgetting) * v + self.forgetting * self.initial_speed
                    for v in after
                ]
            frozen = [
                state == Attribution.WARMUP
                or (
                    state == Attribution.TRANSIENT
                    and self.memory_policy == "selective"
                )
                for state in learning_states
            ]
            # The attribution gate is a hard memory invariant, not just a raw
            # update rule. Global profile regularisation and kinematic
            # projection must not leak neighboring changes into evidence that
            # was explicitly frozen.
            after = self.smooth(after, frozen)
            if (
                self.risk_censored_preserve_downstep
                and self.rule in ("risk_censored", "risk_censored_barrier")
                and self.memory_policy == "selective"
            ):
                # Symmetric smoothing can erase a valid negative risk update:
                # neighboring faster segments raise the local value, then the
                # monotonic risk guard clips it back to the old memory. Treat
                # the unsmoothed update as a one-sided cap before the existing
                # kinematic projection, which can spread deceleration upstream.
                for i, step in self.risk_adaptive_step.items():
                    if step < -1e-6 and learning_states[i] == Attribution.VALID:
                        requested_cap = max(self.v_min, before[i] + step)
                        after[i] = min(after[i], requested_cap)
            after = self.limit_acceleration(after, frozen)
            bounded = []
            for i, value in enumerate(after):
                if frozen[i]:
                    bounded.append(before[i])
                    continue
                value = min(max(value, self.v_min), self.v_max)
                # Smoothing/projection couples neighboring segments and can
                # otherwise undo the attribution gate. Unsafe evidence may
                # never raise memory; saturation may only hold or lower it.
                if self.memory_policy == "selective" and learning_states[i] in (
                    Attribution.UNSAFE, Attribution.SATURATED
                ):
                    value = min(value, before[i])
                # Risk-adaptive updates are spatially coupled by smoothing and
                # the acceleration projection. Do not let a low-risk neighbor
                # push a higher-risk (or undersampled) VALID segment upward
                # after its own multiplicative update asked to hold/decrease.
                if (
                    self.rule in ("risk_adaptive", "risk_censored", "risk_censored_barrier")
                    and self.memory_policy == "selective"
                    and (
                        i not in self.risk_adaptive_effective_risk
                        or self.risk_adaptive_effective_risk[i] >= self.risk_adaptive_target
                        or i in self.risk_adaptive_trend_gated
                    )
                ):
                    value = min(value, before[i])
                if (
                    self.risk_censored_execution_weighting
                    and self.rule in ("risk_censored", "risk_censored_barrier")
                ):
                    # Neighbor smoothing must not restore positive speed that
                    # this segment's execution evidence did not support.
                    requested_step = self.risk_adaptive_step.get(i, 0.0)
                    if requested_step >= 0.0:
                        value = min(value, before[i] + requested_step)
                bounded.append(value)
            after = bounded
            after = self.apply_incident_speed_ceiling(after)
            if self.post_envelope_kinematic_projection:
                after = self.project_profile_downward(after, frozen)

        changed = sum(1 for a, b in zip(before, after) if abs(a - b) > 1e-6)
        dropped = min((a - b for a, b in zip(before, after)), default=0.0)
        self.v_mem = after
        if self.stability_speed_ceilings is not None:
            self.stability_speed_ceilings = [self.v_max] * self.n_segments
            self.stability_guard_segments.clear()
        self.publish(before, after, states, trigger)

        counts = {}
        for s in states:
            counts[s] = counts.get(s, 0) + 1
        summary = " ".join(
            f"{self.name_of(k)}={v}" for k, v in sorted(counts.items())
        )
        label = f"lap {self.lap}" if trigger != "lap_boundary" else f"lap {self.lap} -> {new_lap}"
        self.get_logger().info(
            f"{label} [{trigger}]: {changed}/{self.n_segments} segments changed, "
            f"v_mem mean {sum(before)/len(before):.2f} -> {sum(after)/len(after):.2f} m/s, "
            f"largest drop {-dropped:+.2f} m/s | {summary}"
            + (
                f" | lateral_p95={self.tracking_p95_lateral:.3f}m "
                f"eta_scale={self.tracking_eta_scale:.3f} "
                f"eta_eff={self.eta_up * self.tracking_eta_scale:.3f}m/s"
                if self.rule == "tracking_adaptive" and self.tracking_p95_lateral is not None
                else ""
            )
            + (
                f" | tracking_guarded={sum(1 for x in self.segment_tracking_scale.values() if x < 0.999)}"
                f" tracking_downshifted={sum(1 for x in self.segment_tracking_step.values() if x < 0.0)}"
                f" global_lateral_p95={self.tracking_p95_lateral:.3f}m"
                if self.rule == "tracking_local_guard" and self.tracking_p95_lateral is not None
                else ""
            )
        )

        self.persist(new_lap, before, states, learning_states)
        self.lap = new_lap
        self.clear_accumulators()

    def apply_alim_fuzzy_update(self, speed_before, states):
        """Update A_lim from delayed local tracking/steering evidence.

        Alp et al. activate ILC after two laps. The main paper does not publish
        its tuned a1/a2 values; defaults reconstruct the continuous piecewise
        curve from the displayed endpoint increments. Samples are shifted
        backwards by T_buf using measured speed to account for control delay.
        """
        if self.alim is None:
            self.alim = [self.alim_initial] * self.n_segments
        self.alim_before = list(self.alim)
        self.alim_delta = [0.0] * self.n_segments
        self.alim_rms_e = {}
        self.alim_max_e = {}
        self.alim_max_steer = {}

        if self.lap >= self.alim_learning_start_lap and self.curvature and self.alim_samples:
            count = [0] * self.n_segments
            sum_sq = [0.0] * self.n_segments
            max_e = [0.0] * self.n_segments
            max_steer = [0.0] * self.n_segments
            ds = self.segment_length
            for s, speed, error, steer in self.alim_samples:
                target_s = (s - max(0.0, speed) * self.alim_buffer_s) % self.track_length
                target = int(target_s / ds) % self.n_segments
                count[target] += 1
                sum_sq[target] += error * error
                max_e[target] = max(max_e[target], error)
                max_steer[target] = max(max_steer[target], steer)

            rms = [math.sqrt(sum_sq[i] / count[i]) if count[i] else 0.0
                   for i in range(self.n_segments)]
            candidate = update_acceleration_limits(
                self.alim,
                [value * self.alim_error_scale for value in rms],
                [value * self.alim_error_scale for value in max_e],
                max_steer,
                a1=self.alim_a1, a2=self.alim_a2,
                min_accel=self.alim_min, max_accel=self.alim_max,
            )
            for i in range(self.n_segments):
                if count[i] < self.alim_min_samples:
                    candidate[i] = self.alim[i]
                    continue
                self.alim_rms_e[i] = rms[i]
                self.alim_max_e[i] = max_e[i]
                self.alim_max_steer[i] = max_steer[i]
                delta = candidate[i] - self.alim[i]
                # Optional project-specific write gate. The paper's fuzzy law
                # uses lateral error and steering directly; it does not add a
                # discrete attribution-state veto.
                if self.alim_use_attribution_gate and states[i] != Attribution.VALID:
                    delta = min(0.0, delta) if states[i] == Attribution.UNSAFE else 0.0
                candidate[i] = min(max(self.alim[i] + delta, self.alim_min), self.alim_max)
                self.alim_delta[i] = candidate[i] - self.alim[i]
            self.alim = candidate

        if not self.curvature or len(self.curvature) != self.n_segments:
            self.get_logger().error("ALIM fuzzy needs curvature on SpeedProfile; holding v_mem")
            return list(speed_before)

        profile = velocity_profile_from_alim(
            self.alim, self.curvature, self.segment_length, v_max=self.v_max
        )
        return [min(max(v, self.v_min), self.v_max) for v in profile]

    def update_tracking_metrics(self, states):
        """Calculate global and per-segment lateral P95 from VALID samples.

        WARMUP, transient, unsafe, saturated, and missing samples do not
        calibrate the step. The global metric drives tracking_adaptive; local
        metrics drive tracking_local_guard.
        """
        valid_lateral = []
        for seg, lateral in self.lateral_samples:
            if not 0 <= seg < len(states):
                continue
            state = states[seg]
            include = state == Attribution.VALID
            if self.memory_policy in ("naive", "decay"):
                include = state != Attribution.WARMUP
            if include:
                valid_lateral.append(lateral)
        if len(valid_lateral) < max(100, self.n_segments * 8):
            self.tracking_p95_lateral = None
            self.segment_tracking_p95 = {}
            self.segment_tracking_scale = {}
            return
        valid_lateral.sort()
        index = min(len(valid_lateral) - 1, int(0.95 * len(valid_lateral)))
        p95 = valid_lateral[index]
        self.tracking_p95_lateral = p95
        if self.rule == "tracking_adaptive":
            if p95 <= self.tracking_p95_target:
                self.tracking_eta_scale = 1.0
            else:
                fraction = min(
                    1.0,
                    (p95 - self.tracking_p95_target)
                    / (self.tracking_p95_limit - self.tracking_p95_target),
                )
                self.tracking_eta_scale = max(
                    self.tracking_min_eta_scale,
                    1.0 - fraction * (1.0 - self.tracking_min_eta_scale),
                )

        by_segment = {}
        for seg, lateral in self.lateral_samples:
            if not 0 <= seg < len(states):
                continue
            include = states[seg] == Attribution.VALID
            if self.memory_policy in ("naive", "decay"):
                include = states[seg] != Attribution.WARMUP
            if include:
                by_segment.setdefault(seg, []).append(lateral)
        self.segment_tracking_p95 = {}
        self.segment_tracking_scale = {}
        for seg, values in by_segment.items():
            if len(values) < self.tracking_local_min_samples:
                continue
            values.sort()
            idx = min(len(values) - 1, int(0.95 * len(values)))
            local_p95 = values[idx]
            self.segment_tracking_p95[seg] = local_p95
            if local_p95 <= self.tracking_p95_target:
                scale = 1.0
            elif local_p95 >= self.tracking_p95_limit:
                scale = 0.0
            else:
                scale = 1.0 - (
                    (local_p95 - self.tracking_p95_target)
                    / (self.tracking_p95_limit - self.tracking_p95_target)
                )
            self.segment_tracking_scale[seg] = scale

    def risk_censored_learning_states(self, states):
        """Remove feasibility-only labels from the learner, not the safety monitor.

        The attribution node gives ``r_max`` priority over SATURATED. Since
        ``r_max`` includes full-throttle speed shortfall, that can freeze a
        segment whose actual lateral/stability/actuator channels are below the
        existing unsafe-clear threshold. Reclassify only that narrow signature
        for this learner: enough local samples, no loss-of-control event, at
        least one observed feasibility/saturation condition, and the maximum
        of every physical-risk channel no greater than the unchanged 0.8 clear
        threshold. The ROS attribution topic and all external safety stops are
        left untouched.
        """
        learning_states = list(states)
        self.risk_censored_reclassified.clear()
        for seg, state in enumerate(states):
            safe = self.risk_censored_safety_samples.get(seg, ())
            acc = self.risk_detail.get(seg)
            if should_reclassify_as_learning_valid(
                state=state,
                unsafe_state=Attribution.UNSAFE,
                saturated_state=Attribution.SATURATED,
                samples=len(safe),
                min_samples=self.risk_adaptive_min_samples,
                safety_peak=max(safe) if safe else float("inf"),
                feasibility_peak=(
                    float(acc["r_feasibility"]) if acc is not None else 0.0
                ),
                shortfall_samples=self.risk_censored_shortfall_counts.get(seg, 0),
                loss_of_control=seg in self.loss_segments,
            ):
                learning_states[seg] = Attribution.VALID
                self.risk_censored_reclassified.add(seg)
        return learning_states

    def update_risk_adaptive_metrics(
        self, states, samples_by_segment=None, additive_log_update=False
    ):
        """Combine risk, local tracking quality and its lap-to-lap trend.

        Low-risk segments use a larger logarithmic gain. The gain tapers to
        the nominal value near the risk target. If local P95 lateral error
        rises by the configured amount, upward learning freezes for that
        segment for one lap.
        """
        self.risk_adaptive_p95 = {}
        self.risk_adaptive_lateral_p95 = {}
        self.risk_adaptive_lateral_risk = {}
        self.risk_adaptive_effective_risk = {}
        self.risk_adaptive_factor = {}
        self.risk_adaptive_gain = {}
        self.risk_adaptive_tracking_trend = {}
        self.risk_adaptive_trend_gated = set()
        samples_by_segment = samples_by_segment or self.risk_samples
        for seg, values in samples_by_segment.items():
            if seg < 0 or seg >= len(states):
                continue
            state = states[seg]
            include = state == Attribution.VALID
            if self.memory_policy in ("naive", "decay"):
                include = state != Attribution.WARMUP
            if not include:
                continue
            if len(values) < self.risk_adaptive_min_samples:
                continue
            lateral_p95 = self.segment_tracking_p95.get(seg)
            if lateral_p95 is None:
                # A risk-only observation cannot justify a speed increase when
                # local path-tracking quality was not adequately observed.
                continue
            values = sorted(values)
            idx = min(len(values) - 1, int(0.95 * (len(values) - 1)))
            risk = values[idx]
            lateral_risk = self.risk_adaptive_target * (
                lateral_p95 / self.risk_adaptive_lateral_target
            )
            effective_risk = max(risk, lateral_risk)
            previous_lateral_p95 = self.previous_segment_tracking_p95.get(seg)
            tracking_trend = (
                lateral_p95 - previous_lateral_p95
                if previous_lateral_p95 is not None else 0.0
            )
            if additive_log_update:
                # The residual is dimensionless; raw_update maps it to m/s
                # with eta_up. Unlike exp(gain * residual) * v, this does not
                # make the same risk evidence produce larger steps as v grows.
                gain = self.risk_censored_log_step
            elif effective_risk <= self.risk_adaptive_low_risk_threshold:
                gain = self.risk_adaptive_low_risk_log_gain
            elif effective_risk < self.risk_adaptive_target:
                fraction = (
                    (self.risk_adaptive_target - effective_risk)
                    / (self.risk_adaptive_target - self.risk_adaptive_low_risk_threshold)
                )
                gain = self.risk_adaptive_log_gain + fraction * (
                    self.risk_adaptive_low_risk_log_gain - self.risk_adaptive_log_gain
                )
            else:
                gain = self.risk_adaptive_log_gain
            trend_gated = (
                effective_risk < self.risk_adaptive_target
                and previous_lateral_p95 is not None
                and tracking_trend >= self.risk_adaptive_tracking_trend_gate
            )
            if trend_gated:
                gain = 0.0
            ratio = (self.risk_adaptive_target + self.risk_adaptive_epsilon) / (
                effective_risk + self.risk_adaptive_epsilon
            )
            log_residual = math.log(ratio)
            factor = 1.0 if additive_log_update else math.exp(gain * log_residual)
            self.risk_adaptive_p95[seg] = risk
            self.risk_adaptive_lateral_p95[seg] = lateral_p95
            self.risk_adaptive_lateral_risk[seg] = lateral_risk
            self.risk_adaptive_effective_risk[seg] = effective_risk
            self.risk_adaptive_factor[seg] = factor
            self.risk_adaptive_gain[seg] = gain
            self.risk_adaptive_tracking_trend[seg] = tracking_trend
            if additive_log_update:
                self.risk_censored_log_residual[seg] = (
                    0.0 if trend_gated else log_residual
                )
            if trend_gated:
                self.risk_adaptive_trend_gated.add(seg)

        # Keep only the latest valid, adequately sampled local P95 values. A
        # missing segment in this lap cannot reuse stale trend evidence.
        self.previous_segment_tracking_p95 = dict(self.segment_tracking_p95)

    def raw_update(self, before, states):
        """Ungated law. This alone is the Naive baseline."""
        after = []
        for i, v in enumerate(before):
            r = self.worst_risk.get(i)
            if r is None:  # segment not traversed this lap
                after.append(v)
                continue
            eta = self.eta_up
            if self.rule in ("risk_censored", "risk_censored_barrier"):
                risk_p95 = self.risk_adaptive_p95.get(i)
                effective_risk = self.risk_adaptive_effective_risk.get(i)
                log_residual = self.risk_censored_log_residual.get(i)
                safety_values = self.risk_censored_safety_samples.get(i, ())
                safety_peak = max(safety_values) if safety_values else None
                if i in self.loss_segments:
                    step = -self.eta_down
                    self.risk_adaptive_step[i] = step
                    after.append(v + step)
                elif safety_peak is not None and safety_peak >= 1.0:
                    step = -self.eta_down * (safety_peak - 1.0)
                    self.risk_adaptive_step[i] = step
                    after.append(v + step)
                elif risk_p95 is None or effective_risk is None or log_residual is None:
                    after.append(v)
                elif self.rule == "risk_censored":
                    step = self.risk_censored_log_step * log_residual
                    step = self.cap_warmup_positive_step(i, v, step, log_residual)
                    if self.risk_censored_execution_weighting:
                        step = weight_positive_update(
                            step,
                            self.risk_censored_execution_confidence.get(i, 0.0),
                        )
                    self.risk_adaptive_step[i] = step
                    after.append(v + step)
                else:
                    step = barrier_log_step(
                        v, self.v_min, self.v_max,
                        log_residual, self.risk_censored_log_step,
                        self.risk_censored_down_log_step,
                    )
                    step = self.cap_warmup_positive_step(i, v, step, log_residual)
                    if self.risk_censored_execution_weighting:
                        step = weight_positive_update(
                            step,
                            self.risk_censored_execution_confidence.get(i, 0.0),
                        )
                    self.risk_adaptive_step[i] = step
                    after.append(v + step)
                continue
            if self.rule == "risk_adaptive":
                risk_p95 = self.risk_adaptive_p95.get(i)
                effective_risk = self.risk_adaptive_effective_risk.get(i)
                factor = self.risk_adaptive_factor.get(i)
                # Severe combined risk keeps the established asymmetric
                # recovery law; missing risk or lateral evidence cannot
                # justify an increase.
                if risk_p95 is None or effective_risk is None or factor is None:
                    after.append(v)
                elif max(r, effective_risk) >= 1.0:
                    step = -self.eta_down * (max(r, effective_risk) - 1.0)
                    self.risk_adaptive_step[i] = step
                    after.append(v + step)
                else:
                    step = v * (factor - 1.0)
                    self.risk_adaptive_step[i] = step
                    after.append(v + step)
                continue
            if self.rule == "tracking_adaptive":
                eta *= self.tracking_eta_scale
            elif self.rule == "tracking_local_guard":
                local_p95 = self.segment_tracking_p95.get(i)
                scale = self.segment_tracking_scale.get(i, 1.0)
                if (
                    local_p95 is not None
                    and local_p95 >= self.tracking_local_downshift_limit
                ):
                    step = -min(self.tracking_local_downshift, max(0.0, v - self.v_min))
                else:
                    step = eta * scale * max(0.0, 1.0 - r)
                self.segment_tracking_step[i] = step
                after.append(v + step)
                continue
            if r < 1.0:
                after.append(v + eta * (1.0 - r))
            else:
                after.append(v - self.eta_down * (r - 1.0))
        return after

    def cap_warmup_positive_step(self, segment, speed_before, step, log_residual):
        """Bound low-confidence lap-0 increases by a multiplicative log step.

        The warm-up gain is dimensionless and can be matched to an established
        risk-adaptive gain. Downward barrier steps are untouched. Once lap-0
        evidence has been consumed, the normal CSRL additive step is used.
        """
        if (
            self.lap != 0
            or self.risk_censored_warmup_log_gain <= 0.0
            or step <= 0.0
            or log_residual is None
            or log_residual <= 0.0
        ):
            return step
        cap = max(
            0.0,
            speed_before * math.expm1(
                self.risk_censored_warmup_log_gain * log_residual
            ),
        )
        self.risk_censored_step_before_warmup_cap[segment] = step
        self.risk_censored_warmup_step_cap[segment] = cap
        return min(step, cap)

    def history_aware_update(self, before, states):
        """M4/M5: quality-weighted recent execution history with trend damping.

        The upward step uses only VALID observations. ``rho`` is the fraction
        of the configured recent-lap window supported by execution-quality
        evidence; absent and non-VALID laps therefore reduce confidence rather
        than masquerading as zero risk. Confirmed loss of control gets an
        independent downward update and cannot be averaged away. M5 separates
        dynamic risk from lateral tracking quality and attenuates only upward
        learning when local tracking error is high.
        """
        after = list(before)
        h = self.history_length
        prior_slots = max(0, h - 1)

        for i, state in enumerate(states):
            acc = self.risk_detail.get(i)
            samples = int(acc["samples"]) if acc else 0
            if self.rule == "history_tracking" and samples:
                risk_peak = max(
                    float(acc["r_boundary"]), float(acc["r_stability"]),
                    float(acc["r_actuator"]),
                )
                risk_mean = float(acc["r_dynamic_sum"] / samples)
            else:
                risk_peak = float(self.worst_risk.get(i, 0.0))
                risk_mean = float(acc["r_max_sum"] / samples) if samples else 0.0

            q = 0.0
            if state == Attribution.VALID and samples:
                speed_error_rms = (
                    acc["speed_error_sq_sum"] / samples
                ) ** 0.5
                tracking_quality = math.exp(-speed_error_rms / self.history_error_scale)
                feasibility_quality = max(
                    0.0, 1.0 - min(1.0, float(acc["r_feasibility"]))
                )
                # Steering effort is not treated as poor execution unless it is
                # at the limit; a large but ordinary steering angle is not a
                # safety event.
                actuator = float(acc["r_actuator"])
                actuator_quality = 1.0 if actuator < 0.9 else max(0.0, (1.0 - actuator) / 0.1)
                q = tracking_quality * feasibility_quality * actuator_quality

            history = self.execution_history.setdefault(i, [])
            prior = history[-prior_slots:] if prior_slots else []
            prior_valid = [x for x in prior if x["q"] > 0.0]
            prior_rbar = (
                sum(x["q"] * x["risk"] for x in prior_valid)
                / sum(x["q"] for x in prior_valid)
                if prior_valid else None
            )

            record = {"q": q, "risk": risk_mean, "state": int(state)}
            window = prior + [record]
            valid_window = [x for x in window if x["q"] > 0.0]
            rho = min(1.0, sum(x["q"] for x in valid_window) / h)
            rbar = (
                sum(x["q"] * x["risk"] for x in valid_window)
                / sum(x["q"] for x in valid_window)
                if valid_window else None
            )
            delta_risk = max(0.0, rbar - prior_rbar) if rbar is not None and prior_rbar is not None else 0.0

            tracking_quality = 1.0
            if self.rule == "history_tracking":
                local_p95 = self.segment_tracking_p95.get(i)
                tracking_quality = (
                    1.0 / (1.0 + (local_p95 / self.history_tracking_reference) ** 2)
                    if local_p95 is not None else 0.0
                )

            history.append(record)
            del history[:-h]
            self.history_metrics[i] = {
                "n": len(valid_window), "rho": rho, "q": q,
                "rbar": rbar, "delta_risk": delta_risk,
                "tracking_quality": tracking_quality,
            }

            if state == Attribution.UNSAFE:
                drop = self.eta_down * max(0.0, risk_peak - 1.0)
                if i in self.loss_segments:
                    drop += self.history_loc_drop
                after[i] = before[i] - min(self.history_max_step_down, drop)
            elif state == Attribution.VALID and rbar is not None:
                step = (
                    self.eta_up * rho * max(0.0, 1.0 - rbar)
                    / (1.0 + self.history_trend_lambda * delta_risk)
                )
                step *= tracking_quality
                after[i] = before[i] + min(self.history_max_step_up, step)
            # SATURATED, TRANSIENT and WARMUP are frozen by the shared gate.

        return after

    def apply_gate(self, before, raw, states):
        """Attribution decides whether each raw step is allowed to land."""
        gated = list(before)
        unsafe = set()

        for i, state in enumerate(states):
            if state == Attribution.VALID:
                gated[i] = raw[i]
            elif state == Attribution.UNSAFE:
                # A classifier can call the segment unsafe before ``r_max``
                # crosses the raw update's neutral point of 1.0. Never let
                # that combination turn an unsafe label into upward learning.
                gated[i] = min(before[i], raw[i])
                unsafe.add(i)
            elif state == Attribution.SATURATED:
                # Stop exploring upward. Optionally pull memory toward what the
                # car actually achieved, so the reference stops drifting above
                # a speed the vehicle cannot reach.
                if self.soft_cap and i in self.max_speed_seen:
                    gated[i] = min(before[i], max(self.v_min, self.max_speed_seen[i]))
                else:
                    gated[i] = before[i]
            else:
                # TRANSIENT and WARMUP: frozen. The evidence does not describe
                # what v_mem can do here, so it must not modify v_mem.
                gated[i] = before[i]

        # Risk signals lag their cause: a car that goes unstable mid-corner
        # usually entered too fast. Punishing only the segment where risk peaked
        # would never fix the entry.
        span = max(1, int(round(self.pre_buffer_m / self.segment_length)))
        for i in unsafe:
            drop = before[i] - gated[i]
            if drop <= 0.0:
                continue
            for k in range(1, span + 1):
                j = (i - k) % self.n_segments
                if states[j] in (Attribution.TRANSIENT, Attribution.WARMUP):
                    continue
                taper = drop * (1.0 - k / (span + 1.0))
                gated[j] = min(gated[j], before[j] - taper)
        return gated

    def smooth(self, v, frozen=None):
        """Laplacian smoothing on the closed loop.

        A cheap stand-in for the ||D^2 v||^2 regulariser: the profile must stay
        executable, and a point-to-point jump in the reference is not. Frozen
        WARMUP/TRANSIENT entries are boundary conditions and remain unchanged.
        """
        out = list(v)
        n = len(out)
        frozen = frozen or [False] * n
        for _ in range(self.smooth_iters):
            smoothed = list(out)
            for i in range(n):
                if frozen[i]:
                    continue
                smoothed[i] = out[i] + self.lambda_smooth * (
                    out[(i - 1) % n] - 2.0 * out[i] + out[(i + 1) % n]
                )
            out = smoothed
        return out

    def limit_acceleration(self, v, frozen=None):
        """Make the profile kinematically followable.

        Used only so the reference can be executed. It is not a vehicle model
        and is not claimed as a contribution. When either endpoint is frozen,
        project the free endpoint where possible; never change frozen memory.
        """
        out = list(v)
        n = len(out)
        frozen = frozen or [False] * n
        ds = self.segment_length
        limit = 2.0 * self.a_max * ds
        for _ in range(2):  # two passes so limits propagate across the loop seam
            for i in range(n):
                j = (i + 1) % n
                if out[j] ** 2 > out[i] ** 2 + limit:
                    if not frozen[j]:
                        out[j] = (out[i] ** 2 + limit) ** 0.5
                    elif not frozen[i]:
                        out[i] = max(out[i], max(0.0, out[j] ** 2 - limit) ** 0.5)
            for i in range(n - 1, -1, -1):
                j = (i - 1) % n
                if out[j] ** 2 > out[i] ** 2 + limit:
                    if not frozen[j]:
                        out[j] = (out[i] ** 2 + limit) ** 0.5
                    elif not frozen[i]:
                        out[i] = max(out[i], max(0.0, out[j] ** 2 - limit) ** 0.5)
        return out

    def project_profile_downward(self, v, frozen=None):
        """Enforce the configured speed-squared gradient without raising memory.

        For every cyclic pair, require |v[j]^2-v[i]^2| <= 2*a_max*ds.
        When an edge is infeasible, lower only its faster endpoint. This is a
        one-sided feasibility projection: it cannot undo an external speed
        ceiling or write upward into WARMUP/TRANSIENT-frozen memory. It may
        lower nearby free bins to join a capped/frozen value smoothly.
        """
        out = [float(value) for value in v]
        n = len(out)
        if n < 2 or self.segment_length <= 0.0 or self.a_max <= 0.0:
            return out
        frozen = list(frozen or [False] * n)
        if len(frozen) != n:
            raise ValueError("frozen mask length must match speed profile")
        # SpeedProfile stores float32 arrays. Keep a 1e-3 m/s^2 internal
        # reserve so a profile that is feasible in Python double precision
        # remains <= a_max after ROS serialization and bag decoding.
        a_projection = max(0.0, self.a_max - 1e-3)
        limit = 2.0 * a_projection * self.segment_length
        for _ in range(4 * n):
            changed = False
            for i in range(n):
                j = (i + 1) % n
                delta_sq = out[j] ** 2 - out[i] ** 2
                if delta_sq > limit + 1e-9 and not frozen[j]:
                    out[j] = math.sqrt(max(0.0, out[i] ** 2 + limit))
                    changed = True
                elif delta_sq < -limit - 1e-9 and not frozen[i]:
                    out[i] = math.sqrt(max(0.0, out[j] ** 2 + limit))
                    changed = True
            if not changed:
                break
        residual_edges = sum(
            1 for i in range(n)
            if abs(out[(i + 1) % n] ** 2 - out[i] ** 2) > limit + 1e-5
        )
        if residual_edges:
            self.get_logger().error(
                "post-envelope kinematic projection left "
                f"{residual_edges} infeasible edge(s), likely fixed/fixed conflicts"
            )
        reduced = sum(1 for old, new in zip(v, out) if new < float(old) - 1e-6)
        if reduced:
            max_drop = max(float(old) - new for old, new in zip(v, out))
            self.get_logger().info(
                "post-envelope one-sided feasibility projection: "
                f"{reduced} bins lowered; max={max_drop:.3f} m/s; "
                f"residual_edges={residual_edges}; a_max={self.a_max:.2f} m/s^2"
            )
        return out

    # ------------------------------------------------------------------

    def publish(self, before, after, states, trigger="lap_boundary"):
        profile = SpeedProfile()
        profile.header.stamp = self.get_clock().now().to_msg()
        profile.lap = int(self.lap)
        profile.segment_length_m = float(self.segment_length)
        profile.track_length = float(self.segment_length * self.n_segments)
        profile.v_mem = [float(v) for v in after]
        profile.v_cmd = [float(v) for v in after]
        profile.curvature = list(self.curvature or [])
        self.pub_profile.publish(profile)

        update = MemoryUpdate()
        update.header.stamp = profile.header.stamp
        update.lap = int(self.lap)
        update.update_rule = self.rule
        update.memory_policy = self.memory_policy
        update.trigger = trigger
        update.v_mem_before = [float(v) for v in before]
        update.v_mem_after = [float(v) for v in after]
        update.state_per_segment = [int(s) for s in states]
        if self.rule == "alim_fuzzy" and self.alim is not None:
            update.a_lim_before_mps2 = [float(v) for v in self.alim_before]
            update.a_lim_after_mps2 = [float(v) for v in self.alim]
            update.a_lim_delta_mps2 = [float(v) for v in self.alim_delta]
        self.pub_update.publish(update)

    def persist(self, lap, before, states, learning_states=None):
        """Snapshot memory and the evidence behind it at every lap boundary.

        Runs are long; a crash on lap 18 should not cost the whole run, and the
        analysis step should not have to replay bags to see how memory evolved.

        The row carries why each write happened, not just its result: the state
        that gated it and every risk channel that fed the decision. Without the
        channels a segment that stopped rising is indistinguishable from one
        that was never driven, and SATURATED cannot be told from UNSAFE after
        the fact -- which is the one distinction the attribution gate exists to
        make.

        Segments the car did not traverse this lap are written with empty risk
        fields rather than zeros: zero risk and no evidence are opposite
        claims, and averaging them later would quietly flatter the learner.
        """
        if not self.run_dir:
            return
        directory = os.path.join(os.path.expanduser(self.run_dir), "v_mem")
        os.makedirs(directory, exist_ok=True)
        path = os.path.join(directory, f"lap_{lap:03d}.csv")

        learning_states = list(states) if learning_states is None else learning_states
        columns = (
            ["segment", "memory_policy", "v_mem_before", "v_mem_after",
             "incident_speed_ceiling_mps", "state"]
            + (["learning_state"] if self.rule in ("risk_censored", "risk_censored_barrier") else [])
            + ["samples", "r_max"]
            + list(RISK_MAX_FIELDS)
            + ["beta_abs_max_rad", "yaw_rate_abs_max_radps", "speed_error_abs_max_mps"]
            + ["v_achieved_mps"]
        )
        if self.rule == "alim_fuzzy":
            columns += [
                "a_lim_before_mps2", "a_lim_after_mps2", "a_lim_delta_mps2",
                "alim_rms_lateral_m", "alim_max_abs_lateral_m",
                "alim_max_steering_deg",
            ]
        columns += [
               "history_n", "history_rho", "history_q",
               "history_rbar", "history_delta_risk", "history_tracking_quality",
               "tracking_p95_lateral_m",
               "tracking_eta_scale", "tracking_eta_effective_mps",
               "tracking_segment_p95_m", "tracking_segment_eta_scale",
               "tracking_segment_step_mps"]
        if self.rule == "risk_adaptive":
            columns += [
                "risk_adaptive_p95", "risk_adaptive_lateral_p95_m",
                "risk_adaptive_lateral_risk", "risk_adaptive_effective_risk",
                "risk_adaptive_gain", "risk_adaptive_tracking_trend_m",
                "risk_adaptive_trend_gated", "risk_adaptive_factor",
                "risk_adaptive_step_mps",
            ]
        elif self.rule in ("risk_censored", "risk_censored_barrier"):
            columns += [
                "risk_censored_safety_p95", "risk_censored_feasibility_fraction",
                "risk_censored_reclassified", "risk_censored_lateral_p95_m",
                "risk_censored_effective_risk", "risk_censored_gain",
                "risk_censored_log_residual", "risk_censored_step_mps",
                "risk_censored_step_pre_warmup_cap_mps",
                "risk_censored_warmup_step_cap_mps",
                "risk_censored_execution_weight", "risk_censored_execution_samples",
            ]
        with open(path, "w", encoding="utf-8") as handle:
            handle.write(",".join(columns) + "\n")
            for i, v in enumerate(self.v_mem):
                acc = self.risk_detail.get(i)
                row = [
                    str(i),
                    self.memory_policy,
                    f"{before[i]:.4f}",
                    f"{v:.4f}",
                    f"{self.incident_speed_ceiling[i]:.4f}"
                    if self.incident_speed_ceiling is not None else "",
                    self.name_of(states[i]),
                ]
                if self.rule in ("risk_censored", "risk_censored_barrier"):
                    row.append(self.name_of(learning_states[i]))
                row.append(str(acc["samples"]) if acc else "0")
                if acc is None:
                    row += [""] * (1 + len(RISK_MAX_FIELDS) + len(RISK_ABS_FIELDS))
                else:
                    row.append(f"{self.worst_risk.get(i, 0.0):.4f}")
                    row += [f"{acc[name]:.4f}" for name in RISK_MAX_FIELDS]
                    row += [f"{acc[name]:.5f}" for name in RISK_ABS_FIELDS]
                achieved = self.max_speed_seen.get(i)
                row.append(f"{achieved:.4f}" if achieved is not None else "")
                if self.rule == "alim_fuzzy":
                    a_before = self.alim_before[i] if i < len(self.alim_before) else self.alim[i]
                    row += [
                        f"{a_before:.5f}", f"{self.alim[i]:.5f}",
                        f"{self.alim_delta[i]:.5f}",
                        f"{self.alim_rms_e[i]:.5f}" if i in self.alim_rms_e else "",
                        f"{self.alim_max_e[i]:.5f}" if i in self.alim_max_e else "",
                        f"{self.alim_max_steer[i]:.5f}" if i in self.alim_max_steer else "",
                    ]
                hm = self.history_metrics.get(i)
                if hm is None:
                    row += [""] * 6
                else:
                    row += [
                        str(hm["n"]), f"{hm['rho']:.6f}", f"{hm['q']:.6f}",
                        f"{hm['rbar']:.6f}" if hm["rbar"] is not None else "",
                        f"{hm['delta_risk']:.6f}",
                        f"{hm.get('tracking_quality', 1.0):.6f}",
                    ]
                if self.rule in ("tracking_adaptive", "tracking_local_guard", "risk_adaptive", "history_tracking"):
                    row += [
                        f"{self.tracking_p95_lateral:.6f}"
                        if self.tracking_p95_lateral is not None else "",
                        f"{self.tracking_eta_scale:.6f}",
                        f"{self.eta_up * self.tracking_eta_scale:.6f}",
                    ]
                    if self.rule in ("tracking_local_guard", "risk_adaptive"):
                        row += [
                            f"{self.segment_tracking_p95[i]:.6f}"
                            if i in self.segment_tracking_p95 else "",
                            f"{self.segment_tracking_scale[i]:.6f}"
                            if i in self.segment_tracking_scale else "",
                            f"{self.segment_tracking_step[i]:.6f}"
                            if i in self.segment_tracking_step else "",
                        ]
                    elif self.rule == "history_tracking":
                        row += [
                            f"{self.segment_tracking_p95[i]:.6f}"
                            if i in self.segment_tracking_p95 else "",
                            "", "",
                        ]
                    else:
                        row += ["", "", ""]
                else:
                    row += ["", "", "", "", "", ""]
                if self.rule == "risk_adaptive":
                    row += [
                        f"{self.risk_adaptive_p95[i]:.6f}" if i in self.risk_adaptive_p95 else "",
                        f"{self.risk_adaptive_lateral_p95[i]:.6f}" if i in self.risk_adaptive_lateral_p95 else "",
                        f"{self.risk_adaptive_lateral_risk[i]:.6f}" if i in self.risk_adaptive_lateral_risk else "",
                        f"{self.risk_adaptive_effective_risk[i]:.6f}" if i in self.risk_adaptive_effective_risk else "",
                        f"{self.risk_adaptive_gain[i]:.6f}" if i in self.risk_adaptive_gain else "",
                        f"{self.risk_adaptive_tracking_trend[i]:.6f}" if i in self.risk_adaptive_tracking_trend else "",
                        "true" if i in self.risk_adaptive_trend_gated else "false" if i in self.risk_adaptive_effective_risk else "",
                        f"{self.risk_adaptive_factor[i]:.6f}" if i in self.risk_adaptive_factor else "",
                        f"{self.risk_adaptive_step[i]:.6f}" if i in self.risk_adaptive_step else "",
                    ]
                elif self.rule in ("risk_censored", "risk_censored_barrier"):
                    total_samples = int(acc["samples"]) if acc else 0
                    censored_fraction = (
                        self.risk_censored_feasibility_counts.get(i, 0) / total_samples
                        if total_samples else None
                    )
                    row += [
                        f"{self.risk_adaptive_p95[i]:.6f}" if i in self.risk_adaptive_p95 else "",
                        f"{censored_fraction:.6f}" if censored_fraction is not None else "",
                        "true" if i in self.risk_censored_reclassified else "false",
                        f"{self.risk_adaptive_lateral_p95[i]:.6f}" if i in self.risk_adaptive_lateral_p95 else "",
                        f"{self.risk_adaptive_effective_risk[i]:.6f}" if i in self.risk_adaptive_effective_risk else "",
                        f"{self.risk_adaptive_gain[i]:.6f}" if i in self.risk_adaptive_gain else "",
                        f"{self.risk_censored_log_residual[i]:.6f}" if i in self.risk_censored_log_residual else "",
                        f"{self.risk_adaptive_step[i]:.6f}" if i in self.risk_adaptive_step else "",
                        f"{self.risk_censored_step_before_warmup_cap[i]:.6f}"
                        if i in self.risk_censored_step_before_warmup_cap else "",
                        f"{self.risk_censored_warmup_step_cap[i]:.6f}"
                        if i in self.risk_censored_warmup_step_cap else "",
                        f"{self.risk_censored_execution_confidence[i]:.6f}"
                        if i in self.risk_censored_execution_confidence else "",
                        str(len(self.risk_censored_execution_weights.get(i, ()))),
                    ]
                handle.write(",".join(row) + "\n")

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
